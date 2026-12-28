"""Offline preview of centerline direction during sustained forward travel."""
import numpy as np
from pathlib import Path
import cv2, sys, json

def preview_features(frame):
    g=cv2.cvtColor(cv2.resize(frame,(320,180)),cv2.COLOR_BGR2GRAY)[110:160]
    ink=cv2.subtract(cv2.GaussianBlur(g,(0,0),4),g)
    z=cv2.resize(ink,(40,10),interpolation=cv2.INTER_AREA).astype(float)
    z=z-z[:,::-1]
    return z.ravel()/max(1,np.linalg.norm(z))

def train(folder):
    cmd=np.loadtxt(folder/'commands.csv',delimiter=',',skiprows=1)
    trace=np.loadtxt(folder/'road_trace.csv',delimiter=',',skiprows=1)
    t=cmd[:,1]
    slope=np.full(len(t),np.nan)
    slope[trace[:,0].astype(int)]=np.arctan2(trace[:,2]-trace[:,3],22)
    cap=cv2.VideoCapture(str(folder/'camera.avi'))
    data=[]
    for i in range(len(t)):
        ok,f=cap.read()
        if not ok:raise ValueError(i)
        j,k=np.searchsorted(t,[t[i]+.45,t[i]+.75])
        if k>=len(t) or k-j<3 or np.min(cmd[i:k,3])<=128:continue
        y=slope[j:k]
        if np.isfinite(y).sum()<3 or not np.isfinite(slope[i]) or np.nanstd(y)>.22:continue
        data.append((i,preview_features(f),slope[i],np.nanmedian(y)))
    cap.release()
    idx,x,now,ahead=map(np.asarray,zip(*data))
    fit=idx<3780
    test=idx>=3900
    a=x[fit]
    w=np.linalg.solve(a.T@a+2*np.eye(a.shape[1]),a.T@ahead[fit])
    pred=x@w
    report={'train':int(fit.sum()),'test':int(test.sum())}
    for name,v in [('current',now),('learned',pred),('straight',np.zeros_like(now))]:
        report[name]=float(np.degrees(np.abs(v[test]-ahead[test])).mean())
    print(report)
    (folder/'preview_metrics.json').write_text(json.dumps(report,indent=2))
    np.save(folder/'preview.npy',w)
if __name__=='__main__':train(Path(sys.argv[1]))
