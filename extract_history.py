from pathlib import Path
import cv2,numpy as np,json,csv
from concurrent.futures import ProcessPoolExecutor
from rc_race import settings,model_for
from autonomy import Detector
root=Path('output')
out=root/'history'
def sources():
    for pat in ['*.avi','practice-fpv.mp4','assisted-drive.mp4','lesson-*/camera.avi','run[0-9]*.npz']:
        yield from sorted(root.glob(pat))
    for p in sorted(root.glob('races/*/fpv.mp4')):
        if json.loads((p.parent/'config.json').read_bytes())['mode']=='physical':
            yield p

def extract(p):
    cv2.setNumThreads(1)
    cfg=settings(True)
    d=Detector(model_for(True),cfg)
    times=[]
    if p.name=='fpv.mp4':
        with p.with_name('commands.csv').open() as f:
            times=[float(r['capture_monotonic']) for r in csv.DictReader(f) if r['capture_monotonic']]
    if p.suffix=='.npz':
        a=np.load(p)
        frames=a['images']
        times=a['data'][:,0]
        fps=25
    else:
        cap=cv2.VideoCapture(str(p),cv2.CAP_FFMPEG,[cv2.CAP_PROP_N_THREADS,1])
        fps=cap.get(5) or 25
        frames=stream(cap)
    rows=[]
    t=-1
    for i,frame in enumerate(frames):
        prev=t
        t=float(times[i]-times[0]) if i<len(times) else t+1/fps
        if i and (t-prev>cfg.timeout or t<=prev):
            d=Detector(model_for(True),cfg)
        lane=d.detect(frame,t)
        row=[t]+[0.]*10
        if lane is not None:
            x,z=lane.center.T
            row=[t,lane.confidence,lane.clearance,float(lane.inferred),lane.error,len(x),*np.interp([1,1.25,1.5,1.75,2],z,x)]
        rows.append(row)
    np.save(out/('-'.join(p.relative_to(root).parts)+'.npy'),np.array(rows))
    return str(p),len(rows)
def stream(cap):
    while True:
        ok,f=cap.read()
        if not ok:break
        yield f
    cap.release()
if __name__=='__main__':
    out.mkdir(exist_ok=True)
    with ProcessPoolExecutor(7) as pool:
        for p,n in pool.map(extract,sources()):print(p,n,flush=True)
