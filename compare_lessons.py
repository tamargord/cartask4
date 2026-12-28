"""Compare forward steering on held-out sections of a new manual drive."""
from pathlib import Path
import csv, sys, json
import cv2
import numpy as np
from lesson import features


def load(folder):
    v=cv2.VideoCapture(str(folder/'camera.avi'))
    x,y=[],[]
    with (folder/'commands.csv').open() as stream:
        for row in csv.DictReader(stream):
            ok,f=v.read()
            if not ok:
                raise ValueError('missing video frame')
            if int(row['throttle'])>128:
                x.append(features(f))
                y.append((int(row['steering'])-128)/64)
    v.release()
    return np.array(x),np.array(y)


def ridge(x,y):
    z=np.vstack([x,x.reshape(-1,6,16)[:,:,::-1].reshape(-1,96)])
    return np.linalg.solve(z.T@z+20*np.eye(96),z.T@np.r_[y,-y])


def nearest(x,y,q):
    # Compare local contrast patterns in the lower part of the image.
    def norm(a):
        return a/np.maximum(np.linalg.norm(a,axis=1,keepdims=True),1e-6)
    sim=norm(q)@norm(x).T
    ids=np.argpartition(-sim,14,axis=1)[:,:15]
    return y[ids].mean(axis=1)


def main(first,second):
    a,b=load(first)
    x,y=load(second)
    if len(y)<40:
        raise ValueError('Need more forward samples')
    preds={'straight':np.zeros(len(y)),'first_only':np.clip(x@ridge(a,b),-1,1),
           'second_only':np.zeros(len(y)),'both':np.zeros(len(y)),'both_neighbors':np.zeros(len(y))}
    for test in np.array_split(np.arange(len(y)),5):
        keep=np.abs(np.arange(len(y))-(test[0]+test[-1])/2)>(len(test)/2+20)
        train=np.vstack([a,x[keep]])
        labels=np.r_[b,y[keep]]
        preds['second_only'][test]=np.clip(x[test]@ridge(x[keep],y[keep]),-1,1)
        preds['both'][test]=np.clip(x[test]@ridge(train,labels),-1,1)
        preds['both_neighbors'][test]=nearest(train,labels,x[test])
    report={}
    for key,p in preds.items():
        report[key]={'mae':float(abs(y-p).mean())}
        for val,name in [(-1,'left'),(0,'straight'),(1,'right')]:
            if (y==val).any():
                report[key][name]=float((np.round(p[y==val])==val).mean())
    print(report)
    (second/'comparison.json').write_text(json.dumps(report,indent=2))
    X=np.vstack([a,x])
    Y=np.r_[b,y]
    np.savez_compressed(second/'combined.npz',weights=ridge(X,Y),examples=X,labels=Y)


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
