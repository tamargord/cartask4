"""Offline pure pursuit with ideal pose feedback. Run from the project root."""
import csv
import cv2 as cv
import numpy as np
from pathlib import Path

# Clockwise reference points on the dashed line in the 700 x 500 preview.
DASHES = [(207,52),(490,49),(576,46),(609,59),(629,101),(640,221),
          (641,364),(628,410),(583,435),(550,442),(516,424),(503,366),
          (488,256),(465,219),(420,199),(337,197),(252,203),(215,221),
          (196,275),(185,394),(176,422),(144,442),(101,440),(66,418),
          (56,366),(52,178),(61,87),(80,61),(114,56)]


def route(size):
    points = np.array(DASHES + DASHES[:1]) * (np.array(size)/[700,500])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    samples = np.arange(0,s[-1],1.)
    line = np.column_stack([np.interp(samples,s,v) for v in points.T])
    return np.mean([np.roll(line,k,axis=0) for k in range(-33,34)],axis=0)


def drive(line, field, radius, lookahead, laps=3):
    pos, yaw = line[0].copy(), 0.
    progress = 0
    delay = [0.]*3
    frames = []
    gap = np.inf
    for tick in range(5000):
        direction = np.array([np.cos(yaw),np.sin(yaw)])
        side = np.array([-direction[1],direction[0]])
        box = np.rint([pos+a*34*direction+b*18*side
                       for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]]).astype(np.int32)
        x,y,w,h = cv.boundingRect(box)
        if x<0 or y<0 or x+w>field.shape[1] or y+h>field.shape[0]:
            return 'outside',0,frames
        body = cv.fillConvexPoly(np.zeros((h,w),np.uint8),box-(x,y),1)
        clearance = field[y:y+h,x:x+w][body>0].min()
        gap = min(gap,clearance)
        # Local search prevents jumping between adjacent straights.
        indices = progress + np.arange(-10,21)
        progress = int(indices[np.argmin(np.linalg.norm(line[indices%len(line)]-pos,axis=1))])
        frames.append([tick,*pos,yaw,clearance,progress/len(line)])
        if clearance <= 0:
            return 'contact',0,frames
        if progress >= laps*len(line) and pos[0]>=line[0,0] and direction[0]>.95:
            return 'finished',gap,frames
        delta = line[(progress+lookahead)%len(line)]-pos
        curvature = 2*(delta@side)/(delta@delta)
        delay.append(np.clip(curvature,-1/radius,1/radius))
        pos += 3*direction  # 3 mm per 40 ms
        yaw += 3*delay.pop(0)
    return 'timeout',gap,frames


if __name__ == '__main__':
    size = (1000,700)
    line = route(size)
    mask = cv.resize(cv.imread('road28-mask.png',0),size,interpolation=cv.INTER_NEAREST)
    field = cv.distanceTransform(mask,cv.DIST_L2,cv.DIST_MASK_PRECISE)
    Path('output').mkdir(exist_ok=True)
    best = None
    with open('output/road28-trials.csv','w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['radius_mm','lookahead_mm','status','gap_mm','laps'])
        for radius in (80,100,110,120,150,200,250,300):
            for look in (55,75,95,115,135):
                status,gap,frames = drive(line,field,radius,look)
                writer.writerow([radius,look,status,round(float(gap),2),round(frames[-1][-1],3)])
                if status=='finished' and (best is None or (radius,gap)>best[:2]):
                    best = radius,gap,look,frames
    if best is None:
        raise RuntimeError('No complete run')
    radius,gap,look,frames = best
    print(radius,gap,look,frames[-1])
    np.savetxt('output/road28-drive.csv',frames,delimiter=',',fmt='%.6f',
               header='tick,x_mm,y_mm,yaw_rad,gap_mm,laps',comments='')
