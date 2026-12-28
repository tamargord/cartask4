"""Learn visible paper-road geometry offline. No motor interface."""
from pathlib import Path
import csv,json,sys
import cv2
import numpy as np

# Approximate dashed line x at y=140,162 on 320x180 frames, 3900:5221:60.
CHECK=np.array([(99,92),(274,210),(213,222),(147,176),(153,182),(116,141),
 (111,125),(88,118),(81,90),(66,75),(67,57),(114,92),(153,137),(174,173),
 (160,160),(140,151),(125,144),(104,138),(109,137),(109,137),(109,137),
 (108,137),(108,137)])

VALIDATION=np.array([(175,120),(285,257),(235,241),(157,175),(138,159),(150,177),
 (117,142),(111,138),(112,130),(92,129),(84,112),(80,91),(69,80),(61,69),
 (61,58),(82,64),(119,100),(139,121),(181,176),(169,168),(153,152),
 (161,168),(129,144),(119,138)])

def marks(frame):
    gray=cv2.cvtColor(cv2.resize(frame,(320,180)),cv2.COLOR_BGR2GRAY)[108:]
    mask=cv2.subtract(cv2.GaussianBlur(gray,(0,0),4),gray)>40
    boxes=cv2.connectedComponentsWithStats(mask.astype('uint8'))[2][1:]
    pts=[(x+(w-1)/2,y+(h-1)/2) for x,y,w,h,a in boxes
         if y>=18 and 2<=w<=19 and 2<=h<=16 and 5<=a<=90 and x>6 and x+w<314]
    return np.array(sorted(pts,key=lambda r:r[1])).reshape(-1,2)

def dashes(frame):
    p=marks(frame)
    if len(p)<4:return None
    # Longest smooth chain of separated marks, allowing sharp bends.
    chains=[]
    for i,(x,y) in enumerate(p):
        best=[i]
        for j,(u,v) in enumerate(p[:i]):
            dy=y-v
            if not 3<=dy<=21 or abs(x-u)>3.8*dy:continue
            chain=chains[j]
            if len(chain)>=2:
                a,b=p[chain[-2]]
                if abs(np.arctan2(x-u,dy)-np.arctan2(u-a,v-b))>.65:continue
            if len(chain)+1>len(best):best=chain+[i]
        chains.append(best)
    valid=[c for c in chains if len(c)>=4 and p[c[0],1]<=38 and p[c[-1],1]>=49
           and p[c[-1],1]-p[c[0],1]>=19]
    if not valid:return None
    chain=p[max(valid,key=lambda c:(len(c),p[c[-1],1]-p[c[0],1]))]
    x,y=chain.T
    coef=np.polyfit((y-43)/15,x,2)
    if np.max(abs(np.polyval(coef,(y-43)/15)-x))>5:return None
    return np.polyval(coef,(np.array([32,54])-43)/15)

def feature(frame):
    g=cv2.cvtColor(cv2.resize(frame,(320,180)),cv2.COLOR_BGR2GRAY)[128:]
    m=cv2.subtract(cv2.GaussianBlur(g,(0,0),4),g)
    v=cv2.resize(m,(64,8),interpolation=cv2.INTER_AREA).flatten().astype('float32')
    return v/max(np.linalg.norm(v),1e-6)

def predict(frame,bank,targets):
    scores=bank@feature(frame)
    ids=np.argpartition(scores,-9)[-9:]
    if np.median(scores[ids])<.53:return None
    pts=targets[ids]
    if np.max(np.std(pts,axis=0))>15:return None
    return np.median(pts,axis=0)

def centerline(frame,bank,targets):
    direct=dashes(frame)
    if direct is not None:return direct
    pair=predict(frame,bank,targets)
    if pair is None:return None
    x,y=marks(frame).T
    support=y[abs(x-(pair[0]+(y-32)*(pair[1]-pair[0])/22))<9]
    if len(support)>=3 and min(support)<=38 and max(support)>=49:
        return pair

def run(folder):
    cap=cv2.VideoCapture(str(folder/'camera.avi'))
    with (folder/'commands.csv').open() as f: rows=list(csv.DictReader(f))
    features,labels,ids,checks=[],[],[],{}
    with (folder/'road_trace.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['frame','seconds','far_x','near_x'])
        for i,row in enumerate(rows):
            ok,frame=cap.read()
            if not ok:raise ValueError(i)
            if i in range(3900,5273,60) or i in range(3930,4890,40):checks[i]=frame
            pair=dashes(frame)
            if pair is None:continue
            writer.writerow([i,row['seconds'],*pair.round(2)])
            if i<3800 and int(row['throttle'])>128:
                features.append(feature(frame)); labels.append(pair); ids.append(i)
    cap.release()
    bank=np.stack(features); targets=np.stack(labels)
    np.savez_compressed(folder/'road_geometry.npz',bank=bank,targets=targets,frame_ids=ids)
    print(len(rows),len(bank))
    report=dict(frames=len(rows),examples=len(bank))
    for name,start,step,refs in [('development',3900,60,CHECK),('validation',3930,40,VALIDATION)]:
        report[name]={'sample_count':len(refs)}
        for method,fn in [('direct',dashes),('combined',lambda f:centerline(f,bank,targets))]:
            errors=[]
            for k,ref in enumerate(refs):
                est=fn(checks[start+k*step])
                if est is not None:errors.append(abs(est-ref))
            report[name][method]=dict(accepted=len(errors),mae=np.mean(errors,axis=0).tolist(),
                                      worst=np.max(errors,axis=0).tolist())
    (folder/'road_metrics.json').write_text(json.dumps(report,indent=2))
    print(report)
if __name__=='__main__':run(Path(sys.argv[1]))
