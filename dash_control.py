"""Fit steering arcs to perspective-corrected markings. No global pose or map."""
import cv2 as cv
import numpy as np
from autonomy import Command, Lane


class DashControl:
    def __init__(self, ground, cfg):
        self.ground, self.cfg = ground, cfg
        self.k = np.linspace(-3.6,3.6,121)
        s = np.linspace(ground.first, max(.83,ground.first*2),36)
        angle = self.k[:,None]*s
        x = s*np.sinc(angle/(2*np.pi))**2*angle/2
        z = s*np.sinc(angle/np.pi)
        self.paths = np.stack((x,z),axis=-1)
        normal = np.stack((np.cos(angle),-np.sin(angle)),axis=-1)
        self.edges = [self.paths+d*normal for d in (-cfg.width/2,0,cfg.width/2,-cfg.width/4,cfg.width/4)]
        self.valid = np.abs(angle)<1.65
        self.valid[self.valid.sum(axis=1)<6] = False
        self.render = True
        self.center_adjust = 0.
        self.motion = None
        if ground.model.get('motion'):
            from motion_model import Motion
            self.motion = Motion.parse(ground.model['motion'])
        self.grid = None
        self.missing = 0.
        self.preview = 0.
        self.last_image = None
        self.frozen = 0.
        self.depth = int(s[-1]*100)+10

    def prepare(self,frame):
        self.ground.prepare(frame)
        z,x = np.indices((self.depth,301))
        self.grid = self.ground.project(np.c_[x.ravel()-150,z.ravel()]*.01).reshape(*x.shape,2)
        h,w = frame.shape[:2]
        u,v = self.grid.transpose(2,0,1)
        visible = (u>1)&(u<w-2)&(v>1)&(v<h-2)
        self.visible = visible
        self.indices = []
        for edge in self.edges:
            a,b = np.rint(edge*100).astype(int).transpose(2,0,1)
            a += 150
            inside = (a>=0)&(a<=300)&(b>=0)&(b<self.depth)
            a,b = a.clip(0,300),b.clip(0,self.depth-1)
            self.indices.append((a,b,inside & visible[b,a] & self.valid))

    def update(self,frame,prev,dt):
        if self.grid is None or self.ground.shape!=frame.shape:
            self.prepare(frame)
        c = self.cfg
        gray = cv.remap(cv.cvtColor(frame,cv.COLOR_BGR2GRAY),self.grid,None,cv.INTER_LINEAR,
                        borderMode=cv.BORDER_REPLICATE)
        # Detect stuck decoders even when frame timestamps advance.
        if self.last_image is not None and np.array_equal(frame,self.last_image):
            self.frozen += dt
        else:
            self.frozen = 0.
        self.last_image = frame.copy()
        if self.frozen >= min(.16,c.timeout):
            return Command(guidance='Frozen camera')
        ink = self.visible & (gray<130)&(cv.subtract(cv.blur(gray,(17,17)),gray)>25)
        dist = cv.distanceTransform(np.uint8(~ink),cv.DIST_L2,3)
        votes = []
        for a,b,visible in self.indices:
            votes.append(np.maximum(0,1-dist[b,a]/12)*visible)
        left,dash,right,a,b = votes
        support = left+right+1.2*dash-.75*(a+b)
        score = support.sum(axis=1)/self.valid.sum(axis=1).clip(10)-.025*abs(self.k-prev.curvature)
        i = int(score.argmax())
        if not self.valid[i].any():
            return Command()
        confidence = min(1.,float(support[i,self.valid[i]].mean()))
        if confidence<c.threshold or max(left[i,self.valid[i]].mean(),right[i,self.valid[i]].mean())<.12:
            return Command()
        # Reject isolated stripes and stop on ambiguous starts.
        strengths = [float(v[i,self.valid[i]].mean()) for v in votes[:3]]
        if sorted(strengths)[1]<.04:
            return Command()
        k = float(self.k[i])
        l,p,r = [edge[i,self.valid[i]] for edge in self.edges[:3]]
        inferred = min(strengths[0],strengths[2])<.08
        # An edge outside the field of view on a tight arc cannot be sampled.
        missing = any(strengths[n]<.08 and self.indices[n][2][i].mean()>.30 for n in (0,2))
        self.missing = self.missing+dt if missing else 0.
        if inferred and (not prev.speed or self.missing>c.memory):
            return Command(guidance='Edge lost')
        # Compare longer arcs separately to anticipate a bend before the near fit turns.
        far = support[:,18:].mean(axis=1)-.08*abs(self.k-k)
        j = int(far.argmax())
        ahead = float(self.k[j]) if far[j]>.55 else k
        self.preview = .55*self.preview+.45*ahead
        entry = abs(self.preview)>.48 and abs(k)<.35
        # Locate solid markings in the near field. Only use persistent, roughly
        # parallel pairs here to avoid mistaking a center dash for an edge.
        offset = self.edge_offset(ink,c.width) if abs(k)<.6 else None
        gap = c.width/2-c.body_radius-abs(offset or 0.)
        if gap<=0:
            return Command(guidance='No clearance')
        lane = Lane(l,r,p,confidence,gap,float(p[0,0]) if offset is None else offset,inferred)
        correction = 0.
        risk = min(1.,max(abs(k)*.65,1-confidence,float(inferred)))
        mode = 'Estimate edge' if inferred else 'Center between edges' if strengths[1]<.08 else 'Follow dashes'
        if entry and not inferred:
            risk = max(risk,.72)
            mode = 'Prepare turn'
            if offset is not None and abs(offset)<.04 and gap>.12:
                correction = -np.sign(self.preview)*.07
        if offset is not None and abs(offset)>.10:
            correction = np.clip(offset*2,-.32,.32)
            risk,mode = 1.,'Move away from edge'
        # Bounded steering lead, tuned independently for each direction.
        # A measured profile instead accounts for delay in the rollouts.
        delay = c.camera_delay+c.radio_delay
        lead = min(.30,delay*3.75)*(c.dash_left if k<0 else c.dash_right)
        if self.motion:
            lead = 0.
        demand = (1.25+lead)*k+correction
        if self.ground.model.get('bicycle'):
            # The simulated steering angle already maps directly to curvature.
            # Anticipate delay by braking on the far fit, without multiplying
            # steady-state curvature or snapping to full lock mid-corner.
            p,adjust = self.follow_dots(ink,k,p)
            lane.center = p
            self.center_adjust = .55*self.center_adjust+.45*adjust
            demand = k+correction+self.center_adjust
            if ahead*k>0 or entry:
                risk = max(risk,min(1.,abs(self.preview)*.72))
            if abs(k)>1.6 and not inferred:
                mode,risk = 'Hairpin',1.
        elif abs(k)>1.6 and not inferred:
            mode,risk = 'Hairpin',1.
            demand = np.sign(k)*max(abs(demand),np.tan(np.radians(c.lock))/c.wheelbase)
        wheel = 50+c.trim+50*np.degrees(np.arctan(demand*c.wheelbase))/c.lock
        wheel = np.clip(wheel,prev.wheel-c.rate*dt,prev.wheel+c.rate*dt)
        speed = min(prev.speed+c.acceleration*dt,c.top-(c.top-c.corner)*risk)
        if self.motion:
            wheel,speed,margin = self.motion.plan(c,prev,dt,k,demand,speed,
                                                  self.ground.model['units_per_mm'],gap)
            if speed<=0:
                return Command(guidance='No clear trajectory')
            lane.clearance = min(lane.clearance,margin)
        cmd = Command(lane,float(np.clip(wheel,0,100)),speed,tuple(p[-1]),k)
        if self.ground.model.get('bicycle'):
            cmd.steering_curvature = float(np.tan(np.radians(c.lock*(cmd.wheel-50)/50))/c.wheelbase)
        turn = self.preview if entry else k
        cmd.prediction = ('Straight' if abs(turn)<.25 else
                          ('Sharp ' if abs(turn)>1.35 else '')+('left' if turn<0 else 'right'))
        cmd.guidance = mode
        if not self.render:
            return cmd
        cmd.bird = self.overhead(gray,ink,(l,p,r))
        # Save actual ink samples separately from the fitted curves for live display.
        rows,cols = np.nonzero(ink)
        visible = rows >= int(self.ground.first*100)
        cmd.scan = self.grid[rows[visible],cols[visible]][::3].astype(np.int32)
        return cmd

    def follow_dots(self,ink,k,fallback):
        """Measure ink perpendicular to the estimated arc, including the near dash."""
        s = np.arange(.19,.84,.01)
        s = s[abs(s*k)<1.6]
        angle = k*s
        normal = np.column_stack((np.cos(angle),-np.sin(angle)))
        arc = np.column_stack((s*np.sinc(angle/(2*np.pi))**2*angle/2,
                               s*np.sinc(angle/np.pi)))
        offsets = np.arange(-11,12)
        grid = (arc[:,None]*100+normal[:,None]*offsets[:,None]+[150,0]).astype('float32')
        samples = cv.remap(ink.view(np.uint8),grid,None,cv.INTER_NEAREST)
        counts = samples.sum(axis=1)
        hits = (counts>=2)&(counts<=7)
        if hits.sum()<4:
            return fallback,0.
        residuals = (samples[hits]@offsets)/counts[hits]*.01
        # Bridge gaps between dashes without inventing points beyond the last one.
        observed = (s>=s[hits][0]) & (s<=s[hits][-1])
        center = arc[observed]+normal[observed]*np.interp(s[observed],s[hits],residuals)[:,None]
        near = s[hits]<.5
        if near.sum()<3:
            return center,0.
        adjustment = np.median(2*residuals[near]/s[hits][near]**2)
        return center,float(np.clip(adjustment,-.35,.35))*.45

    def edge_offset(self,ink,width):
        start = round(self.ground.first*100)
        strip = ink[start:start+16,90:211]
        cols = np.flatnonzero(strip.sum(axis=0)>=len(strip)*.55)
        if len(cols)<2:
            return None
        edges = [group.mean()-60 for group in np.split(cols,np.flatnonzero(np.diff(cols)>1)+1)]
        if abs(edges[-1]-edges[0]-width*100)>8:
            return None
        return float((edges[-1]+edges[0])/200)

    def overhead(self,gray,ink,lines):
        img = cv.cvtColor(gray,cv.COLOR_GRAY2BGR)
        img[~self.visible] = (34,26,19)
        img[ink] = (255,230,50)
        for line,color in zip(lines,[(255,100,20),(0,245,255),(45,220,45)]):
            cv.polylines(img,[np.int32(line*100+[150,0])],False,color,2,cv.LINE_AA)
        cv.arrowedLine(img,(150,2),(150,17),(255,255,255),2,tipLength=.45)
        return cv.flip(img[:,50:251],0)
