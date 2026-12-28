"""Run seeded variations of the photographed board, without motor access."""
import csv
from concurrent.futures import ProcessPoolExecutor
import cv2 as cv
from dash_sim import simulate


def trial(seed):
    cv.setNumThreads(1)
    radius = (80,100)[seed//2%2]
    reverse = bool(seed%2)
    offset = seed*7%21-7
    return seed,radius,reverse,offset,*simulate(radius,reverse,offset=offset,seed=seed)[:3]


if __name__=='__main__':
    from pathlib import Path
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count',type=int,default=100)
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--out',type=Path,default=Path('output/dash-trials.csv'))
    args = parser.parse_args()
    if args.count<=0 or args.start<0 or args.workers<1:
        parser.error('Invalid count, start or workers')
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool, open(args.out,'w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seed','radius_mm','reverse','offset_mm','status','ticks','min_gap_mm'])
        for row in pool.map(trial,range(args.start,args.start+args.count)):
            writer.writerow(row)
            f.flush()
