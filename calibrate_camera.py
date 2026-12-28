"""Estimate intrinsics and a metric inverse perspective map from checkerboard captures."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def calibrate(images, floor, shape, square, origin, first):
    grid = np.zeros((shape[0]*shape[1],3),np.float32)
    grid[:,:2] = np.mgrid[:shape[0],:shape[1]].T.reshape(-1,2)*square
    points = []
    size = None
    for path in [*images, floor]:
        gray = cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
        if gray is None or size and gray.shape[::-1]!=size:
            raise ValueError(f'Unreadable or inconsistent resolution: {path}')
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCornersSB(gray,shape)
        if not found:
            raise ValueError(f'Checkerboard missing: {path}')
        points.append(corners)
    if len(images)<10:
        raise ValueError('Capture at least ten distinct poses')
    rms,K,dist,_,_ = cv2.calibrateCamera([grid]*len(images),points[:-1],size,None,None)
    if not np.isfinite(rms) or rms>1.2:
        raise ValueError(f'Check lens and checkerboard coverage. RMS {rms:.3f}px')
    pixels = cv2.undistortPoints(points[-1],K,dist,P=K).reshape(-1,2)
    # Orient the floor board with columns pointing right and rows toward the car.
    ordered = pixels.reshape(shape[1],shape[0],2)
    if ordered[0,0,0]>ordered[0,-1,0]:
        ordered = ordered[:,::-1]
    if ordered[0,0,1]>ordered[-1,0,1]:
        ordered = ordered[::-1]
    metric = grid[:,:2]*[1,-1]+origin
    H,_ = cv2.findHomography(ordered.reshape(-1,2),metric)
    projected = cv2.perspectiveTransform(ordered.reshape(-1,1,2),H).reshape(-1,2)
    err = float(np.max(np.linalg.norm(projected-metric,axis=1)))
    if not np.isfinite(err) or err>.02:
        raise ValueError('Ground reprojection error exceeds 2 cm')
    return dict(size=size,K=K.tolist(),dist=dist.ravel().tolist(),H=H.tolist(),first=first,
                rms_px=rms,max_ground_error_m=err,estimated=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--shape',type=int,nargs=2,default=(9,6))
    parser.add_argument('--square',type=float,required=True)
    parser.add_argument('--origin',nargs=2,type=float,required=True)
    parser.add_argument('--first',type=float,required=True)
    args = parser.parse_args()
    model = calibrate(sorted(args.folder.glob('pose*.png')),args.folder/'floor.png',
                      tuple(args.shape),args.square,args.origin,args.first)
    Path('calibration.json').write_text(json.dumps(model,indent=2))
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),0,600)
    cv2.imwrite('output/start-marker.png',cv2.copyMakeBorder(marker,100,100,100,100,cv2.BORDER_CONSTANT,value=255))
