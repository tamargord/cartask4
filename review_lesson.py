from pathlib import Path
import sys,csv,cv2,numpy as np,json
from lesson import features
folder=Path(sys.argv[1])
rows=list(csv.DictReader((folder/'commands.csv').open()))
v=cv2.VideoCapture(str(folder/'camera.avi'))
out=cv2.VideoWriter(str(folder/'driving.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),20,(640,360))
assert out.isOpened()
x,y=[],[]
tick=0
for i,row in enumerate(rows):
    ok,f=v.read()
    assert ok
    steer=(int(row['steering'])-128)//64
    drive=int(row['throttle'])-128
    if drive>0:
        x.append(features(f))
        y.append(steer)
    label=('Forward' if drive>0 else 'Reverse' if drive<0 else 'Stop')+' '+['Left','Straight','Right'][steer+1] if drive else 'Stopped'
    cv2.rectangle(f,(0,0),(640,30),(24,24,24),-1)
    cv2.putText(f,'%6.2fs    %s'%(float(row['seconds']),label),(10,22),0,.6,(180,250,200),1,cv2.LINE_AA)
    end=float(rows[i+1]['seconds']) if i+1<len(rows) else float(row['seconds'])+.05
    while tick/20<end:
        out.write(f)
        tick+=1
out.release()
v.release()
x,y=np.array(x),np.array(y)
k=int(.75*len(y))
print('duration',end,'mean baseline MAE',np.mean(abs(y[k:]-np.median(y[:k]))))
print('held-out counts',np.unique(y[k:],return_counts=True))
print('camera age p95',np.percentile([float(r['camera_age_s']) for r in rows],95))
def mirrored(a,b):
    z=np.vstack([a,a.reshape(-1,6,16)[:,:,::-1].reshape(-1,96)])
    return np.linalg.solve(z.T@z+20*np.eye(96),z.T@np.r_[b,-b])
w=mirrored(x[:k],y[:k])
p=np.clip(x[k:]@w,-1,1)
print('mirrored mae',np.mean(abs(p-y[k:])))
for i in [-1,0,1]:
    subset=p[y[k:]==i]
    if len(subset): print(i,subset.mean())
np.savez(folder/'mirrored.npz',weights=mirrored(x,y),mean=np.zeros(96),bias=0.)
