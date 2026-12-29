"""Build a candidate ground-plane calibration from a measured straight section.

No motor or live-camera access. The output is deliberately not installed as
calibration.json: review the reprojection and preflight before deployment.
"""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def make_model(points, size, width, near, far):
    """Points: near-left, near-right, far-left, far-right (image pixels).

    Distances are metres from the rear axle on a centred, straight car.
    """
    p = np.asarray(points, np.float32)
    w, h = size
    if (p.shape != (4, 2) or not np.isfinite(p).all()
            or not np.isfinite([width, near, far]).all()
            or not .15 <= width <= 2 or not .1 <= near < far <= 4
            or far-near < .1 or np.any(p < 0)
            or np.any(p[:, 0] >= w) or np.any(p[:, 1] >= h)):
        raise ValueError("Invalid calibration measurements or image points")
    if (p[0,0] >= p[1,0] or p[2,0] >= p[3,0]
            or min(p[:2,1]) <= max(p[2:,1])
            or cv2.contourArea(p[[0,1,3,2]]) < .003*w*h
            or not cv2.isContourConvex(p[[0,1,3,2]])):
        raise ValueError("Select four distinct, correctly ordered rectangle corners")
    ground = np.float32([[-width/2, near], [width/2, near],
                         [-width/2, far], [width/2, far]])
    H = cv2.getPerspectiveTransform(p, ground)
    if not np.isfinite(H).all() or abs(np.linalg.det(H)) < 1e-12:
        raise ValueError("Degenerate calibration")
    return dict(H=H.tolist(), size=[int(w), int(h)], first=float(near),
                estimated=False, paper_edges=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path, help="Raw image of measured straight section")
    parser.add_argument("--width", required=True, type=float, help="Measured lane width in metres")
    parser.add_argument("--near", required=True, type=float, help="Near cross-section distance in metres")
    parser.add_argument("--far", required=True, type=float, help="Far cross-section distance in metres")
    parser.add_argument("--output", type=Path, default=Path("output/calibration-candidate.json"))
    args = parser.parse_args()
    if args.output.resolve() == Path("calibration.json").resolve():
        parser.error("Save a candidate first; do not overwrite active calibration")
    frame = cv2.imread(str(args.image))
    if frame is None:
        parser.error("Cannot read image")
    h,w = frame.shape[:2]
    scale = min(1., 1000/w, 700/h)
    shown = cv2.resize(frame,(round(w*scale),round(h*scale)))
    points = []
    labels = ("near left", "near right", "far left", "far right")
    name = "Calibration: click in order; Enter=save, R=reset, Esc=cancel"

    def click(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN and len(points)<4:
            points.append((x/scale,y/scale))
    cv2.namedWindow(name)
    cv2.setMouseCallback(name,click)
    try:
        while True:
            canvas=shown.copy()
            for i,(x,y) in enumerate(points):
                pos=(round(x*scale),round(y*scale))
                cv2.circle(canvas,pos,6,(0,255,255),-1)
                cv2.putText(canvas,labels[i],pos,cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),2)
            prompt = "Click "+labels[len(points)] if len(points)<4 else "Enter to save candidate"
            cv2.putText(canvas,prompt,(10,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),2)
            cv2.imshow(name,canvas)
            key=cv2.waitKey(30)&255
            if key==27 or cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1:
                return
            if key in (ord('r'),ord('R')):
                points.clear()
            if key in (10,13) and len(points)==4:
                model=make_model(points,[w,h],args.width,args.near,args.far)
                args.output.parent.mkdir(parents=True,exist_ok=True)
                args.output.write_text(json.dumps(model,indent=2))
                print("Candidate written:",args.output)
                print("Not activated. Verify on separate raw images first.")
                return
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
