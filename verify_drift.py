from extract_history import sources,stream,settings,model_for,cv2,np,json,csv,Path,ProcessPoolExecutor
from autonomy import Pilot,drift_lead
from time import perf_counter_ns

def check(p):
    cv2.setNumThreads(1)
    w=np.array(json.loads(Path('race_drift.json').read_text()))
    cfg=settings(True)
    with p.with_name('commands.csv').open() as f:
        times=[float(r['capture_monotonic']) for r in csv.DictReader(f) if r['capture_monotonic']]
    cap=cv2.VideoCapture(str(p),cv2.CAP_FFMPEG,[cv2.CAP_PROP_N_THREADS,1])
    prev=-1
    durations=[]
    active=total=0
    for i,frame in enumerate(stream(cap)):
        t=times[i] if i<len(times) else prev+.04
        if i==0 or t-prev>cfg.timeout or t<=prev:
            pilot=Pilot(cfg,model_for(True))
            pilot.drift_weights=w
        prev=t
        cmd=pilot.update(frame,t)
        total+=1
        if cmd.target is not None:
            start=perf_counter_ns()
            lead=drift_lead(cmd.lane,cmd.target[0],w)
            durations.append((perf_counter_ns()-start)/1000)
            active+=int(lead!=0)
    return total,active,durations

if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        results=list(pool.map(check,[p for p in sources() if p.name=='fpv.mp4'][-20:]))
    print('frames, nonzero leads, p95 forecast microseconds',sum(r[0] for r in results),
          sum(r[1] for r in results),np.percentile([d for r in results for d in r[2]],95))
