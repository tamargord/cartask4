"""Fit an offset change forecast from extract_history.py, splitting entire recordings."""
import numpy as np
import json
from extract_history import sources,root,out

def samples(a):
    if len(a)<2:return np.empty((0,8))
    t,c,clear,inf,error,n=a[:,:6].T
    good=(c>=.85)&(clear>.08)&(inf==0)&(n>=11)
    breaks=np.cumsum((c<.6)|(clear<=0)|(inf!=0)|(np.diff(t,prepend=-1)>.18)|(np.diff(t,prepend=-1)<=0))
    j=np.searchsorted(t,t+.4).clip(max=len(t)-1)
    use=good&(breaks==breaks[j])&(t[j]-t>=.399)&(t[j]-t<=.49)
    return np.column_stack([error,a[:,6:],n/23,error[j]-error])[use]

if __name__=='__main__':
    paths=[out/('-'.join(p.relative_to(root).parts)+'.npy') for p in sources()]
    held=set([p for p in paths if p.name.startswith('races-')][-20:])
    groups=[[],[]]
    frames=0
    for p in paths:
        a=np.load(p)
        frames+=len(a)
        groups[int(p in held)].append(samples(a))
    train,test=map(np.vstack,groups)
    x,y=train[:,:7],train[:,7]
    w=np.linalg.solve(x.T@x+np.eye(7)*.2,x.T@y)
    print('sources, frames, training pairs, held-out pairs:',len(paths),frames,len(train),len(test))
    for g in groups:print('usable recordings',sum(bool(len(a)) for a in g),'of',len(g))
    def score(a):
        y=a[:,7]
        pred=np.clip(a[:,:7]@w,-.08,.08)
        return np.mean(abs(y)),np.mean(abs(y-pred))
    print('MAE current offset vs forecast',score(test))
    print('improved recordings',sum(score(a)[1]<score(a)[0] for a in groups[1] if len(a)))
    print(w)
    (out/'candidate.json').write_text(json.dumps(w.tolist()))
