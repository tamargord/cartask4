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
    Path('output').mkdir(exist_ok=True)
    with ProcessPoolExecutor(4) as pool, open('output/dash-trials.csv','w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seed','radius_mm','reverse','offset_mm','status','ticks','min_gap_mm'])
        for row in pool.map(trial,range(100)):
            writer.writerow(row)
            f.flush()
