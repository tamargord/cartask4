from pathlib import Path
import numpy as np
import cv2
from collections import deque
from time import perf_counter
from learn_road import centerline

class RoadAssist:
    @staticmethod
    def solid_path(frame):
        """Trace two uninterrupted foreground paint strokes independently of dashes."""
        f = cv2.resize(frame, (320, 180))
        blue, green, red = cv2.split(f)
        ink = (blue.astype(float)-red > 15) & (green < 95)
        path = []
        for row in range(171, 143, -1):
            pixels = np.flatnonzero(ink[row])
            runs = [run.mean() for run in np.split(pixels, np.where(np.diff(pixels)>1)[0]+1)
                    if 2 <= len(run) <= 8 and run[0]>2 and run[-1]<317]
            if not path:
                if len(runs)!=2 or not runs[0]<136<184<runs[1]:
                    return []
                left,right = runs
            else:
                a = [x for x in runs if abs(x-left)<=4]
                b = [x for x in runs if abs(x-right)<=4]
                if len(a)!=1 or len(b)!=1 or len(runs)!=2:
                    break
                left,right = a[0],b[0]
            if not 80<right-left<250:
                break
            path.append((round((left+right)*frame.shape[1]/640),round(row*frame.shape[0]/180)))
        return path[::3] if len(path)>=19 else []

    def check_corner(self, frame, path, corner):
        # Avoid a full opposite lock while already close to that boundary.
        side = np.sign(corner - 50)
        if side * (path[0][0]/frame.shape[1] - .5) < -.10:
            pair = centerline(frame, self.bank, self.targets)
            if pair is not None and side * (pair[1]-160) < -32:
                return float(np.clip(50+.65*(pair[1]-160),0,100))
        return corner

    @staticmethod
    def sweeping_bend(ink, pair, shape):
        """A foreshortened inside edge sweeps across the foreground."""
        rows=[]
        for y in range(168,140,-3):
            xx=np.flatnonzero(ink[2*y])
            runs=[r.mean()/2 for r in np.split(xx,np.where(np.diff(xx)>1)[0]+1)
                  if 2<=len(r)<=20 and r[0]>1 and r[-1]<636]
            if y == 168 and (ink[2*y, -1] or ink[2*y, 0]):continue
            if len(runs) not in (2,3):return []
            rows.append((y,runs))
        if pair is None:
            marks=[(y,r[1]) for y,r in rows if len(r)==3]
            if not 4<=len(marks)<=8 or marks[0][0]-marks[-1][0]<16:return []
            ys,xs=np.asarray(marks).T
            line=np.polyfit(ys,xs,1)
            if max(abs(np.polyval(line,ys)-xs))>6:return []
            pair=np.polyval(line,[140,162])
        far,near=pair
        sign=np.sign(near-160)
        # Dashes can straighten before the car has cleared the inside edge.
        if abs(near-160)<45 or sign*(far-near)<-8:return []
        points=[]
        for y,runs in rows:
            guide=near+(far-near)*(162-y)/22
            ends=[x for x in runs if abs(x-guide)>20]
            if len(ends)!=2:return []
            l,r=ends
            if not l+25<guide<r-25:return []
            if y>=159 and not l<143<177<r:return []
            if points:
                inner,outer=(l-left,r-right) if sign>0 else (right-r,left-l)
                if not 3<=inner<=26 or abs(outer)>5:return []
            left,right=l,r
            points.append((round((l+r)*shape[1]/640),round(y*shape[0]/180)))
        return points

    def recover(self, frame):
        """Only accept paired blue ink runs around a visible dashed guide."""
        pair=centerline(frame,self.bank,self.targets)
        f=cv2.resize(frame,(640,360))
        ink=((f[:,:,0].astype(float)-f[:,:,2]>12)&(f[:,:,1]<90)) | (cv2.cvtColor(f,cv2.COLOR_BGR2GRAY)<60)
        bend=self.sweeping_bend(cv2.cvtColor(f,cv2.COLOR_BGR2GRAY)<80,pair,frame.shape)
        if bend:return bend
        if pair is None:return self.solid_path(frame)
        far,near=pair
        path=[]
        for y in range(168,132,-3):
            center=near+(far-near)*(162-y)/22
            points=np.flatnonzero(ink[2*y])
            runs=[r.mean()/2 for r in np.split(points,np.where(np.diff(points)>1)[0]+1)
                  if 2<=len(r)<=(20 if y>=160 else 12) and r[0]>1 and r[-1]<636]
            left=[x for x in runs if x<center-30]
            right=[x for x in runs if x>center+30]
            if not left or not right:
                if path and prev_y-y>=6:break
                continue
            l,r=max(left),min(right)
            if abs((l+r)/2-center)>min(26,.18*(r-l)) or not 68<r-l<255:break
            if not path:
                if y<159:return []
                # Follow the visible outside stripe down to the foreground
                # when the inside stripe exits the image at a tight turn.
                if not l<141<179<r:
                    if y!=159 or not l<144<176<r:return []
                    side=np.sign(160-near)
                    edge=r if side>0 else l
                    for row in range(160,169):
                        px=np.flatnonzero(ink[2*row])/2
                        stripe=px[abs(px-edge)<6]
                        if not 2<=len(stripe)<=12:return []
                        edge=stripe.mean()
                        if row>=162 and (edge-160)*side<24:return []
                # If a boundary leaves the bottom corner, require the
                # opposite edge to remain clear of the car below this row.
                if y<162:
                    bottom=np.flatnonzero(ink[336])
                    edge=r if near<160 else l
                    if not np.any((abs(bottom/2-edge)<24) &
                                  ((bottom/2-160)*np.sign(edge-160)>24)):
                        return []
            elif max(abs(l-prev_l),abs(r-prev_r))>14:break
            prev_l,prev_r,prev_y=l,r,y
            path.append((round((l+r)*frame.shape[1]/640),round(y*frame.shape[0]/180)))
        return path if len(path)>=7 else []

    def __init__(self, folder):
        with np.load(Path(folder)/'road_geometry.npz') as model:
            self.bank=model['bank']
            self.targets=model['targets']
        self.matches=0
        self.seen=0
        self.history=deque()

    def drift_correction(self, now, near, far):
        """Use recent boundary motion to anticipate a growing lateral error."""
        while self.history and now-self.history[0][0]>.32:
            self.history.popleft()
        if self.history and (now-self.history[-1][0]>.12 or abs(near-self.history[-1][1])>.04):
            self.history.clear()
        self.history.append((now,near))
        dt=now-self.history[0][0]
        if dt<.18 or abs(near-.5)<.04:
            return 0.
        rate=(near-self.history[0][1])/dt
        if rate*(near-.5)<=0 or rate*(far-near)<=0:
            return 0.
        return float(np.clip(100*rate,-15,15))

    def predict(self,frame,path,wheel):
        self.seen+=1
        correction=self.drift_correction(perf_counter(),path[0][0]/frame.shape[1],
                                         path[-1][0]/frame.shape[1])
        pair=centerline(frame,self.bank,self.targets)
        if pair is None:
            return wheel
        far,near=pair
        h,w=frame.shape[:2]
        x,y=np.array(path[::-1]).T
        guide=np.interp(.9*h,y,x)*320/w
        if abs(near-guide)>35 or abs(near-160)>75:
            return wheel
        self.matches+=1
        # Combine cross-track offset and direction of the painted guide.
        target=np.clip(50+.64*(near-160)+1.15*(far-near),0,100)
        blended=wheel+np.clip(.65*(target-wheel),-18,18)
        # Anticipate a bend only if the far boundary midpoint and paint
        # both move toward the same side of the image.
        ahead=x[0]*320/w
        direction=np.sign(far-near)
        if (len(path)>=6 and y[0]<.81*h and abs(far-near)>7
                and direction*(ahead-guide)>14 and direction*(ahead-160)>20
                and direction*(wheel-50)>5 and direction*(near-160)>-10):
            blended+=direction*min(20, .55*abs(ahead-guide))
        if correction*(near-160)>0 and correction*(far-near)>0:
            blended+=correction
        # Prior trials drifted wide when blending reduced an inward turn.
        # Preserve the stronger command while both measurements agree.
        side=np.sign(guide-160)
        if (abs(guide-160)>30 and side*(near-160)>18
                and side*(far-near)>4 and side*(wheel-50)>0):
            blended=50+side*max(side*(blended-50),side*(wheel-50),
                                min(50,abs(guide-160)*1.2))
        return float(np.clip(blended,0,100))




