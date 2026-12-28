from benchmark import simulate,Settings
import cv2
from concurrent.futures import ProcessPoolExecutor
def run(job):
    cv2.setNumThreads(1)
    layout,rev,width=job
    r=simulate(Settings(algorithm='mpc'),layout,seconds=60,reverse=rev,width=width)
    return job,r['status'],r['laps'],round(r['progress'],2),round(r['clearance_m'],3)
if __name__=='__main__':
    jobs=[(layout,rev,w) for layout in ('practice','compact','paper','paper-dec25') for rev in (False,True) for w in ((.58,.66,.74) if 'paper' in layout else (.66,))]
    with ProcessPoolExecutor(6) as pool:
        for result in pool.map(run,jobs):print(result,flush=True)
