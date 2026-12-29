"""FPV-only track perception and control. Ground coordinates are right, forward in metres."""
from dataclasses import dataclass, asdict
from math import atan, hypot, tan, radians, isfinite
import cv2
import numpy as np


@dataclass
class Settings:
    algorithm: str = 'pursuit'
    near: float = .38
    far: float = .68
    gain: float = 1.12
    right_gain: float = 1.
    smoothing: float = .72
    rate: float = 350
    kp: float = 2.6
    kd: float = .22
    top: float = 72
    corner: float = 34
    acceleration: float = 85
    braking: float = 340
    threshold: float = .44
    width: float = .64
    body_radius: float = .115
    wheelbase: float = .15
    lock: float = 28
    trim: float = 0
    memory: float = .48
    timeout: float = .23
    throttle_min: int = 17
    throttle_max: int = 18
    straight_boost_only: bool = False
    anticipate_left: bool = False
    bend_approach: bool = False
    protect_borders: bool = False
    extend_borders: bool = False
    camera_delay: float = .04
    radio_delay: float = .04

    def validate(self):
        if self.algorithm not in ('pursuit', 'pd', 'mpc', 'visual') or not all(
                isfinite(v) for k,v in asdict(self).items() if k != 'algorithm'):
            raise ValueError('Invalid controller')
        if not (0 < self.near < self.far <= 4 and 0 < self.corner <= self.top <= 100
                and 0 < self.smoothing <= 1 and .25 <= self.threshold <= 1
                and .05 <= self.timeout <= .25 and 0 <= self.memory <= .5
                and 0 < self.body_radius < self.width/2 and 0 < self.lock < 80
                and 0 < self.right_gain <= 3
                and min(self.kp,self.gain,self.rate,self.wheelbase,self.acceleration,self.braking)>0
                and min(self.kd,self.radio_delay,self.camera_delay)>=0 and abs(self.trim)<=20
                and type(self.throttle_min) is int and type(self.throttle_max) is int
                and 1 <= self.throttle_min <= self.throttle_max <= 18):
            raise ValueError('Invalid control limits')
        return self


def camera_model(physical=False, focal=175.):
    if physical:
        # Provisional lane-width projection from the onboard straight.
        H = [[1,0,-320],[0,.84,330-.84*213],[0,2.4/.66,-213*2.4/.66]]
        return dict(H=H, size=[640,360], estimated=True, first=.89)
    c,s = np.cos(radians(3)), np.sin(radians(3))
    # Invert the pinhole rays in simulator.Camera.
    den = np.array([0,c,s*focal-179.5*c])
    forward = .08*den+.115*np.array([0,-s,c*focal+179.5*s])
    return dict(H=np.array([[.115,0,-319.5*.115], forward, den]).tolist(),
                size=[640,360], first=.26, estimated=False)


class Ground:
    def __init__(self, model):
        self.model = model
        self.first = model['first']
        self.z = self.first + np.arange(23)*self.first*.055
        self.map = None

    def project(self, points):
        xy = cv2.perspectiveTransform(np.asarray(points,np.float64).reshape(-1,1,2),
                                      self.inverse).reshape(-1,2)
        if self.distorted:
            normalized = (xy-self.K[:2,2])/self.K.diagonal()[:2]
            xyz = np.column_stack((normalized,np.ones(len(xy))))
            xy = cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),self.K,self.dist)[0].reshape(-1,2)
        return xy.astype(np.float32)

    def prepare(self, frame):
        h,w = frame.shape[:2]
        m = self.model
        scale = np.diag([w/m['size'][0],h/m['size'][1],1])
        self.inverse = scale @ np.linalg.inv(m['H'])
        self.distorted = 'K' in m
        if self.distorted:
            self.K = scale @ m['K']
            self.dist = np.array(m['dist'],float)
        # Fuse distortion correction, ROI selection and inverse perspective
        # sampling into one remap. Rectified pixels are spaced 5 mm laterally.
        half = self.model.get('grid_half',180)
        x,z = np.meshgrid(np.arange(-half,half+1)*.005, np.linspace(self.z[0],self.z[-1],89))
        self.map = self.project(np.column_stack((x.ravel(),z.ravel()))).reshape(89,2*half+1,2)
        self.shape = frame.shape
        u,v = self.map.transpose(2,0,1)
        self.visible = (u>3)&(u<w-4)&(v>2)&(v<h-2)

    def _ink(self, frame):
        if self.map is None or frame.shape != self.shape:
            self.prepare(frame)
        bird = cv2.remap(frame,self.map,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        gray = cv2.GaussianBlur(cv2.cvtColor(bird,cv2.COLOR_BGR2GRAY),(3,3),0)
        local = cv2.blur(gray,(37,7))
        ink = (self.visible & (gray<125) & (cv2.subtract(local,gray)>21)).astype(np.uint8)
        ink = cv2.morphologyEx(ink,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        return ink,gray

    def _runs(self,ink,gray):
        for row,light in zip(ink,gray):
            transitions = np.flatnonzero(np.diff(row,prepend=0,append=0)).reshape(-1,2)
            runs = []
            for a,b in transitions.tolist():
                if not 2<=b-a<=28:
                    continue
                if self.model.get('paper_edges',self.model.get('estimated',False)):
                    # A stripe has lighter paper on both sides. The edge of
                    # the yellow sheet has dark floor on just one side.
                    if a<7 or b+7>len(light):
                        continue
                    flank = min(light[a-7:a-2].mean(),light[b+2:b+7].mean())
                    if flank-light[a:b].mean()<22:
                        continue
                runs.append((a,b,(a+b-len(row))*.0025))
            yield runs

    def stripes(self, frame):
        ink,gray = self._ink(frame)
        for runs in self._runs(ink[::4],gray[::4]):
            yield [x for _,_,x in runs]

    def lane_mask(self, frame, lane):
        """Retain observed ink for two fitted borders and at most one interior dash."""
        ink,gray = self._ink(frame)
        mask = np.zeros_like(ink)
        if lane is None:
            return mask
        depths = np.linspace(self.z[0],self.z[-1],len(ink))
        left,right = [np.interp(depths,edge[:,1],edge[:,0]) for edge in (lane.left,lane.right)]
        for i,runs in enumerate(self._runs(ink,gray)):
            if depths[i]>lane.center[-1,1]:
                break
            width = right[i]-left[i]
            for target,tolerance in ((left[i],.12),(right[i],.12),((left[i]+right[i])/2,.23)):
                matches = [run for run in runs if abs(run[2]-target)<tolerance*width]
                if matches:
                    a,b,_ = min(matches,key=lambda run:abs(run[2]-target))
                    mask[i,a:b] = 1
        return mask


@dataclass
class Lane:
    left: np.ndarray
    right: np.ndarray
    center: np.ndarray
    confidence: float
    clearance: float
    error: float
    inferred: bool


def paper_pair_conflict(fit, observed, width):
    """Reject a fitted border that is actually the dashed interior guide.

    A wider second view must show a continuing third stripe outside the
    proposed pair, and the supposed border must lie between the other
    two. Isolated ink is not sufficient evidence.
    """
    support = [[], []]
    interior = 0
    for i, row in enumerate(observed[:len(fit)]):
        a, b = fit[i]
        gap = b-a
        if gap <= 0:
            continue
        tol = min(.065, .14*gap)
        if not any(abs(x-a)<tol for x in row) or not any(abs(x-b)<tol for x in row):
            continue
        if any(a+.24*gap < x < b-.24*gap for x in row):
            interior += 1
            continue
        for side in (0, 1):
            outer = [x for x in row if
                     .55*gap < (a-x if side==0 else x-b) < 1.85*gap
                     and (a-x if side==0 else x-b) > .25*width]
            if len(outer)==1:
                support[side].append((i, outer[0]))
    if interior >= 3:
        return False
    for observations in support:
        # Require four consistent observations; gaps in a dash are allowed.
        for j in range(len(observations)-3):
            block = observations[j:j+4]
            if (block[-1][0]-block[0][0] <= 7 and
                    all(abs(b[1]-a[1]) <= .12*(b[0]-a[0])
                        for a,b in zip(block,block[1:]))):
                return True
    return False


def cold_border_dropout(fit, observed):
    """At cold start, don't accept an interrupted guide as a solid edge.

    Two actual borders can be accepted without a visible dash, but a repeated
    missing run on one side while the opposite stripe remains visible is not
    enough to establish a new boundary pair.
    """
    missing = [0,0]
    longest = [0,0]
    guides = 0
    for i,row in enumerate(observed[:len(fit)]):
        a,b = fit[i]
        span = b-a
        tol = min(.065,.14*span)
        has = [any(abs(x-a)<tol for x in row),any(abs(x-b)<tol for x in row)]
        if has[0] and has[1] and any(a+.24*span<x<b-.24*span for x in row):
            guides += 1
        for k in (0,1):
            missing[k] = missing[k]+1 if not has[k] and has[1-k] else 0
            longest[k] = max(longest[k],missing[k])
    return guides<3 and max(longest)>=2


def straight_width_reference(rows, nominal):
    """Estimate lateral scale only from a straight, directly observed corridor.

    Three marks identify the interior guide and two outer edges; at least four
    near cross-sections must independently support both outer edges. Never
    estimate scale from a two-mark pair or an edge clipped at the start.
    Coordinates are in the provisional projection, not measured metres.
    """
    triples = []
    for i,row in enumerate(rows[:15]):
        if len(row)==3:
            a,m,b = row
        elif len(row)==4 and row[2]-row[1]<.06*nominal:
            a,m,b = row[0],(row[1]+row[2])/2,row[3]
        else:
            continue
        gap = b-a
        if (.65*nominal<=gap<=2.5*nominal and a<0<b
                and .25*gap<m-a<.75*gap and abs(m)<.30*gap):
            triples.append((i,a,m,b))
    if len(triples)<4:
        return None
    q = np.asarray(triples)
    gaps = q[:,3]-q[:,1]
    span = float(np.median(gaps))
    if (np.ptp(gaps)>.14*span or q[-1,0]-q[0,0]<3
            or np.max(np.abs(np.diff(q[:,[1,3]],axis=0)) /
                      np.diff(q[:,0])[:,None])>.055*span):
        return None
    # Require a straight rather than estimating scale on a tight bend.
    fit = np.polynomial.polynomial.polyfit(q[:,0],q[:,[1,3]],1)
    if (np.max(np.abs(fit[1]))>.035*span
            or max(abs(fit[0].mean()),abs(q[:,2].mean()))>.25*span):
        return None
    near = []
    for i,row in enumerate(rows[:7]):
        l,r = fit[0]+i*fit[1]
        if any(abs(x-l)<.085*span for x in row) and any(abs(x-r)<.085*span for x in row):
            near.append(i)
    if len(near)<4 or near[0]>2 or near[-1]<5:
        return None
    factor = nominal/span
    return float(factor) if .40<=factor<=1.10 else None


def guide_center(fit, observed):
    """Follow supported interior markings, falling back to the paired midpoint.

    Narrow, unique marks inside the verified corridor may refine the center.
    Do not extrapolate from a single dash or use a guide outside the corridor.
    """
    mid = fit.mean(axis=1)
    evidence = []
    for i,row in enumerate(observed[:len(fit)]):
        gap = fit[i,1]-fit[i,0]
        candidates = [x for x in row if abs(x-mid[i])<.21*gap]
        if len(candidates)==1:
            evidence.append((i,candidates[0]-mid[i]))
    if len(evidence)<3 or evidence[-1][0]-evidence[0][0]<2:
        return mid
    ids,shift = np.asarray(evidence).T
    if np.max(np.abs(np.diff(shift))/np.diff(ids)) > .08:
        return mid
    indices = np.arange(len(mid))
    correction = np.interp(indices,ids,shift)
    distance = np.min(abs(indices[:,None]-ids),axis=1)
    correction *= np.clip(1-np.maximum(distance-2,0)/5,0,1)
    gap = fit[:,1]-fit[:,0]
    # Bound the correction so a guide cannot override the road corridor.
    return mid+np.clip(correction,-.15*gap,.15*gap)



class Detector:
    def __init__(self, model, config):
        self.ground = Ground(model)
        self.start_view = (Ground(dict(model,grid_half=290))
                           if model.get('paper_edges') and model.get('grid_half',180)<290 else None)
        self.cfg = config
        self.width = config.width
        self.previous = None
        self.paired = -1e6
        self.last = -1e6
        self.scale_locked = False
        self.lateral_scale = float(model.get('lateral_scale',1.))

    def normalize_straight(self, frame):
        # The supplied physical H is provisional. Normalize the horizontal
        # scale once from verified straight-road marks. Preserve forward
        # geometry and never re-estimate scale while following a bend.
        model = self.ground.model
        if (self.scale_locked or frame is None or self.start_view is None
                or not model.get('estimated') or not model.get('paper_edges')):
            return
        factor = straight_width_reference(list(self.start_view.stripes(frame)),self.cfg.width)
        if factor is None:
            return
        self.scale_locked = True
        if .90<=factor<=1.10:
            return
        H = np.array(model['H'],float)
        H[0] *= factor
        self.lateral_scale = factor
        adjusted = dict(model,H=H.tolist(),lateral_scale=factor)
        self.ground = Ground(adjusted)
        self.start_view = Ground(dict(adjusted,grid_half=290))

    def confirm_curve(self, side, sign, observed, width):
        if len(side)<11 or side[0][0]>2 or any(b[0]-a[0]>2 for a,b in zip(side,side[1:])):
            return False
        rows,edge = zip(*side)
        z = self.ground.z[list(rows)]
        slope = np.gradient(edge,z)
        if sign*(edge[-1]-edge[0]) < .12 or max(abs(slope))>2.5:
            return False
        support = []
        for (i,x),m in zip(side,slope):
            gap = .5*width*hypot(1,m)
            if any(abs(sign*(v-x)-gap)<.20*gap for v in observed[i]):
                support.append(i)
        return (len(support)>=4 and support[0]<=6 and support[-1]-support[0]>=5
                and any(b-a>=2 for a,b in zip(support,support[1:])))

    def detect(self, frame, now):
        self.normalize_straight(frame)
        z = self.ground.z
        recent = now-self.last <= self.cfg.memory
        old = self.previous if recent else None
        left, right, guides = [], [], []
        observed = list(self.ground.stripes(frame))
        if self.ground.model.get('paper_edges'):
            # A speck can replace a missing dash in the nearest row.
            # Preserve the two observed edges only when two subsequent
            # sections and the previous frame independently agree.
            if recent and all(len(r)==3 for r in observed[:3]):
                a,d,b = observed[0]
                l,m,r = observed[1]
                u,v,w = observed[2]
                if (max(abs(a-l),abs(b-r),abs(l-u),abs(r-w),abs(m-v))<.055
                        and abs((a+b)/2-old[0])<.06 and abs(m-(l+r)/2)<.08
                        and min(d-a,b-d)<.20*(b-a) and abs(d-m)>.20):
                    observed[0] = [a,b]
            # Ignore a fourth, isolated mark only when both borders and
            # a unique dash continue into the next row and agree with history.
            if recent and len(observed[0])==4 and len(observed[1])==3:
                l,m,r = observed[1]
                row = observed[0]
                matched = [v for v in row[1:-1] if abs(v-m)<.05]
                if (len(matched)==1 and abs(row[0]-l)<.05 and abs(row[-1]-r)<.05
                        and abs((l+r)/2-old[0])<.07 and abs(m-(l+r)/2)<.09
                        and all(abs(v-m)>.15 for v in row[1:-1] if v!=matched[0])):
                    observed[0] = [row[0],matched[0],row[-1]]
            # When only the guide and one edge are visible nearby, a
            # distant triple can expose the false pair. Do not launch
            # from that apparent centre without a nearer full section.
            if not recent and all(len(row)<3 for row in observed[:4]):
                partial = [row for row in observed[:4] if len(row)==2]
                triples = [row for row in observed[4:10] if len(row)==3]
                if (self.start_view is not None and frame is not None and len(partial)>=2
                        and all(r-l<.87*self.width for l,r in partial)):
                    triples = [row for row in list(self.start_view.stripes(frame))[4:10]
                               if len(row)==3]
                if (len(partial)>=2 and len(triples)>=2
                        and all(r-l<.87*self.width for l,r in partial)
                        and all(min(m-l,r-m)>.48*self.width for l,m,r in triples)):
                    return None
            # A stripe entering from outside the image can make the lane
            # appear to widen abruptly. Check that the displaced stripe
            # continues as an interior dash before dropping partial rows.
            for j in (1,2,3):
                if len(observed[j])<2 or any(len(row)!=2 for row in observed[:j]):
                    continue
                for side in (0,-1):
                    direction = -1 if side==0 else 1
                    edge = observed[j][side]
                    dash = observed[j-1][side]
                    other = -1 if side==0 else 0
                    if (direction*(edge-dash)>.19
                            and abs(observed[j][other]-observed[j-1][other])<.08
                            and all(len(row)==3 and abs(row[side]-edge)<.13
                                    and abs(row[1]-dash)<.13
                                    and abs(row[other]-observed[j][other])<.13
                                    and direction*(row[side]-row[1])>.17
                                    for row in observed[j+1:j+3])):
                        observed[:j] = [[] for _ in range(j)]
                        break
        # On a wide bend the nearest row can lose an edge and leave a
        # dash just far enough away to qualify as the second boundary.
        # Require two matching cross sections and a visible interior mark.
        if self.ground.model.get('paper_edges') and recent and len(observed[0])==2:
            a,b = observed[0]
            second,third = observed[1:3]
            # A gap in the dashed guide can interrupt the confirming triples.
            # Require continuous outer edges and agreement with the last centre.
            rows = observed[1:6]
            if (all(len(row) in (2,3) for row in rows)
                    and len(second)==3 and sum(len(row)==3 for row in rows)>=3
                    and all(max(abs(row[0]-second[0]),abs(row[-1]-second[-1]))<.10
                            and abs((row[0]+row[-1])/2-old[0])<.10
                            and (len(row)==2 or abs(row[1]-(row[0]+row[-1])/2)<.09)
                            for row in rows)
                    and min(second[1]-second[0],second[2]-second[1])>.25
                    and ((abs(a-second[0])<.05 and abs(b-second[1])<.05)
                         or (abs(b-second[2])<.05 and abs(a-second[1])<.05))):
                observed[0] = []
            # A one-row dropout still leaves two complete sections if
            # the next dash spans successive samples. Verify the lone
            # edge connects back to the nearest row before using them.
            if len(second)==1 and len(third)==len(observed[3])==3:
                lone = second[0]
                if ((abs(a-lone)<.04 and abs(lone-third[0])<.04)
                        or (abs(b-lone)<.04 and abs(lone-third[-1])<.04)):
                    second,third = [third[0],third[-1]],observed[3]
            if (len(third)==3 and (len(second)==2 or
                    (len(second)==3 and abs(second[1]-third[1])<.06))):
                l,r = second[0],second[-1]
                u,m,v = third
                if (max(abs(l-u),abs(r-v))<.06 and r-l>1.1*self.width
                        and abs(m-(u+v)/2)<.12 and abs(old[0]-(l+r)/2)<.08
                        and ((abs(a-l)<.05 and abs(b-m)<.08 and r-b>.22)
                             or (abs(b-r)<.05 and abs(a-m)<.08 and a-l>.22))):
                    observed[0] = []
        center = old[0] if recent else 0.
        width = self.width
        # At a cold start on a sweeping bend the apparent width can
        # already exceed the straight-road prior. Only seed from two
        # continuous boundaries enclosing a separately observed guide.
        if (not recent and self.ground.model.get('paper_edges')
                and all(len(row)==3 or (len(row)==4 and row[2]-row[1]<.08)
                        for row in observed[:5])):
            # A single dash can split into two close ink runs. Keep the
            # original observations intact for boundary association.
            sections = np.asarray([[r[0],(r[1]+r[-2])/2,r[-1]] for r in observed[:5]])
            for j in range(1,4):
                if len(observed[j])==4:
                    sections[j,1] = np.clip((sections[j-1,1]+sections[j+1,1])/2,
                                            observed[j][1],observed[j][2])
            l,m,r = sections.T
            if (np.all(l < -self.cfg.body_radius) and np.all(r > self.cfg.body_radius)
                    and np.max(abs(np.diff(sections,axis=0)))<.12
                    and np.min(np.diff(sections,axis=1))>.25*self.cfg.width
                    and abs((l[0]+r[0])/2-m[0])<.12*(r[0]-l[0])):
                width = max(width,min(1.2*self.cfg.width,float(np.median(r-l))))
        for i,runs in enumerate(observed):
            if not runs:
                continue
            candidates = []
            paper = self.ground.model.get('paper_edges')
            if paper and recent and i<len(old):
                center = old[i]
            for j,a in enumerate(runs):
                for b in runs[j+1:]:
                    if .72*width <= b-a <= (1.82 if paper else 1.65)*width:
                        score = abs((b+a)/2-center) + .7*abs(b-a-width)
                        # On foreshortened paper bends, the inner dash can
                        # itself be a nominal lane width from one boundary.
                        if paper:
                            interior = [x for x in runs if a+.21*(b-a)<x<b-.21*(b-a)]
                            # Do not reward a pair spanning two distinct
                            # interior markings. A split dash counts once.
                            if interior and interior[-1]-interior[0]<.08:
                                score -= .48*width
                            elif interior:
                                score += width
                        if left and right:
                            score += .75*(abs(a-left[-1][1])+abs(b-right[-1][1]))
                        candidates.append((score,a,b))
            if candidates:
                _,a,b = min(candidates)
                mid = (a+b)/2
                linked = (not left or not right or
                          max(abs(a-left[-1][1]),abs(b-right[-1][1]))<.10)
                if linked and abs(mid-center) < (.085 if left and right else .42*width):
                    left.append((i,a))
                    right.append((i,b))
                    if any(abs(x-mid)<.15*width for x in runs):
                        guides.append(i)
                    center = mid
                    continue
            if recent and i < len(old)+6:
                if any(abs(x-old[min(i,len(old)-1)])<.08 for x in runs):
                    guides.append(i)
                for side,sign in ((left,-1),(right,1)):
                    expected = old[min(i,len(old)-1)]+sign*width/2
                    x = min(runs,key=lambda v:abs(v-expected))
                    if abs(x-expected)<.085:
                        side.append((i,x))
        pairs = sorted({i for i,_ in left} & {i for i,_ in right})
        inferred = len(pairs)<4 or pairs[0]>6
        if inferred:
            if not recent:
                return None
            side,sign = (left,1) if len(left)>=len(right) else (right,-1)
            if len(side)<5 or side[0][0]>6:
                return None
            if now-self.paired>self.cfg.memory+1e-6 or (now-self.paired>.24 and len(guides)<3):
                # A long curve may put the inside stripe completely out of
                # view. Require fresh, separated guide marks at the expected
                # normal distance from a continuous outside edge.
                if not self.confirm_curve(side,sign,observed,width):
                    return None
            left = [(i,x+(sign-1)*width/2) for i,x in side]
            right = [(i,x+(sign+1)*width/2) for i,x in side]
            pairs = [i for i,x in side]
        l,r = dict(left),dict(right)
        # Stop at the first long gap rather than fitting across another road.
        for j in range(1,len(pairs)):
            if pairs[j]-pairs[j-1]>4:
                pairs = pairs[:j]
                break
        if len(pairs)<4:
            return None
        count = pairs[-1]+1
        d = np.array([[l[i],r[i]] for i in pairs])
        if self.ground.model.get('paper_edges') and not inferred:
            # Four paired rows already support a local fit. Check the
            # fifth too, before a clipped edge can switch to the guide.
            for j in range(4,len(pairs)):
                edge = int(np.argmax(abs(d[j-1])))
                if (abs(d[j-1,edge])>.68 and
                        abs(d[j,edge])<abs(d[j-1,edge])-.11):
                    # The outer edge left the ROI and a dash replaced it.
                    pairs,d = pairs[:j],d[:j]
                    count = pairs[-1]+1
                    break
        t = z[:count]-z[0]
        coef = np.polynomial.polynomial.polyfit(t[pairs],d,2 if len(pairs)>=9 else 1)
        fit = np.polynomial.polynomial.polyval(t,coef).T
        residual = np.mean(abs(fit[pairs]-d))
        if residual>.032 and self.ground.model.get('paper_edges') and len(pairs)>=12:
            # A single quadratic can span two turns badly. Keep the near
            # measured section only when both edges support a tighter fit.
            pairs = pairs[:len(pairs)*2//3]
            count = pairs[-1]+1
            d = d[:len(pairs)]
            t = t[:count]
            coef = np.polynomial.polynomial.polyfit(t[pairs],d,2)
            fit = np.polynomial.polynomial.polyval(t,coef).T
            residual = np.mean(abs(fit[pairs]-d))
        if residual>.032 or np.any(fit[:,1]-fit[:,0]<.62*width):
            return None
        near_edges = d[0].copy()
        if self.ground.model.get('paper_edges') and not inferred:
            # At an inflection a global parabola can cut across the inside
            # edge. Anchor both fits to the observed local stripe positions.
            sampled = np.column_stack([np.interp(t,t[pairs],col) for col in d.T])
            local = cv2.GaussianBlur(sampled,(1,3),0,borderType=cv2.BORDER_REPLICATE)
            fit = np.clip(fit,local-.018,local+.018)
            # A clipped outside stripe can delay the first *pair* even
            # when the closer boundary is continuously visible. Trace it
            # back to row zero rather than moving a distant point nearer.
            if self.cfg.extend_borders and recent and 1<=pairs[0]<=5:
                j = int(np.argmin(abs(d[0])))
                n = pairs[0]
                slope = (d[2,j]-d[0,j])/(pairs[2]-n)
                track = []
                for i in range(n):
                    candidates = [v for v in observed[i]
                                  if abs(v-(d[0,j]+(i-n)*slope))<.035]
                    if len(candidates)!=1:
                        break
                    track.append(candidates[0])
                if (len(track)==n and abs(track[0]-(old[0]+(j-.5)*width))<.045
                        and max(abs(np.diff(track+[d[0,j]])))<.055):
                    fit[:n,j] = track
                    near_edges[j] = track[0]
        if self.ground.model.get('paper_edges') and not inferred:
            # Don't seed or renew history with a guide mistaken for an edge.
            # The near grid can clip a real outside stripe for many rows.
            wider = (list(self.start_view.stripes(frame))
                     if self.start_view is not None and frame is not None
                     else observed)
            if paper_pair_conflict(fit, wider, width) or (not recent and cold_border_dropout(fit, wider)):
                self.previous = None
                self.last = self.paired = -1e6
                self.width = self.cfg.width
                return None
        mid = (guide_center(fit,observed) if self.ground.model.get('paper_edges')
               and not inferred else fit.mean(axis=1))
        if self.ground.model.get('paper_edges') and pairs[0]:
            # A steep inside edge can project far beyond the visible image.
            # Use the nearest measured cross-section instead of extrapolating.
            mid[:pairs[0]] = mid[pairs[0]]
        if recent:
            n = min(len(old),len(mid))
            if abs(mid[0]-old[0]) > .2:
                return None
            mid[:n] += .18*(old[:n]-mid[:n])
        confidence = min(1.,.44+.025*len(pairs)+.03*min(4,len(guides))-4*residual)
        if inferred:
            confidence *= .72
        else:
            self.paired = now
            measured = np.median(d[:5,1]-d[:5,0])
            self.width = float(np.clip(.94*width+.06*measured,.8*self.cfg.width,1.2*self.cfg.width))
        self.previous,self.last = mid,now
        self.scale_locked = True
        clearance = min(-fit[0,0],fit[0,1])-self.cfg.body_radius
        if self.ground.model.get('paper_edges'):
            clearance = min(clearance,min(-near_edges[0],near_edges[1])-self.cfg.body_radius)
        return Lane(np.column_stack((fit[:,0],z[:count])),np.column_stack((fit[:,1],z[:count])),
                    np.column_stack((mid,z[:count])),float(confidence),float(clearance),
                    float(mid[0]),inferred)


@dataclass
class Command:
    lane: Lane = None
    wheel: float = 50.
    speed: float = 0.
    target: tuple = None
    curvature: float = 0.
    visual_path: tuple = ()


def bend_preview(rows, anchor, width):
    """Signed steering bias from two continuous borders beyond the pursuit grid."""
    pairs = []
    for row in rows:
        if len(row) not in (2,3):
            break
        a,b = row[0],row[-1]
        if not .88*width < b-a < 1.75*width:
            break
        if not pairs and abs((a+b)/2-anchor)>.065:
            break
        if pairs and max(abs(a-pairs[-1][0]),abs(b-pairs[-1][1]))>.14:
            break
        pairs.append((a,b))
    if len(pairs)<7:
        return 0.
    edges = np.asarray(pairs)
    shift = edges[-2:].mean(axis=0)-edges[:2].mean(axis=0)
    sign = np.sign(shift.mean())
    center = edges.mean(axis=1)
    if sign*((center[-1]-center[-5])-(center[3]-center[0])*4/3)<.055:
        return 0.
    # Reject perspective widening, isolated extra lines and reversals.
    if min(sign*shift)<.07 or min(sign*np.diff(edges[-5:].mean(axis=1)))<.008:
        return 0.
    return float(sign*np.clip((abs(shift.mean())-.13)/.15,0,1))


def corner_observations(rows, lane, width):
    """Return tracked far pairs and guide samples for a verified corridor.

    A tight paper corner can widen substantially in the ground projection;
    its outer boundary may still look straight. Track both observed stripes
    from the verified near corridor, and require the interior guide to bend
    in the same direction as the inside stripe. This is anticipation only,
    not a replacement for a missing lane. None means insufficient evidence.
    """
    if (lane is None or lane.inferred or lane.confidence < .85 or
            len(lane.center) != 23):
        return None
    anchor = np.array([lane.left[-1,0],lane.right[-1,0]])
    prior = anchor.copy()
    pairs, guides = [], []
    missing = 0
    for i,row in enumerate(rows):
        candidates = [np.array([a,b]) for j,a in enumerate(row) for b in row[j+1:]
                      if .75*width < b-a < 2.6*width
                      and max(abs(np.array([a,b])-prior)) < .15*(missing+1)]
        if not candidates:
            missing += 1
            if missing>1:
                break
            continue
        pair = min(candidates,key=lambda v:sum(abs(v-prior)))
        if not pairs and (i>1 or max(abs(pair-anchor))>.12):
            break
        pairs.append((i,*pair))
        prior,missing = pair,0
        interior = [x for x in row if pair[0]+.18*(pair[1]-pair[0]) < x <
                    pair[1]-.18*(pair[1]-pair[0])]
        if len(interior)==1:
            j,x = guides[-1] if guides else (-1,lane.center[-1,0])
            if abs(interior[0]-x)<.12*(i-j)+.04:
                guides.append((i,interior[0]))
    if len(pairs)<5 or len(guides)<3:
        return None
    p,g = np.array(pairs),np.array(guides)
    if (g[-1,0]-g[0,0]<3 or not np.any(np.diff(g[:,0])>=2)
            or g[-1,0]-g[-2,0]>2):
        return None
    return anchor,p,g


def witnessed_corner(rows, lane, width):
    """Signed far-corner evidence; None means insufficient observations."""
    evidence = corner_observations(rows,lane,width)
    if evidence is None:
        return None
    anchor,p,g = evidence
    # Two far guide samples, not a single blob, must support the turn.
    k = np.argmin(abs(p[:,0]-g[-2,0]))
    change = p[k,1:]-anchor
    shift = g[-2:,1]-lane.center[-1,0]
    scores = [0.]
    for side,idx in ((-1,0),(1,1)):
        inside, outside = side*change[idx],side*change[1-idx]
        guide = min(side*shift)
        if (inside>.22*width and guide>.065*width and outside>-.35*width
                and inside+outside>.13*width):
            strength = min(1.,(inside/width-.22)/.65,(guide/width-.065)/.21)
            scores.append(side*strength)
    return float(max(scores,key=abs))


def bend_demand(lane):
    """Signed approach severity from the measured heading of both borders."""
    if lane.inferred or lane.confidence < .8 or len(lane.center) < 10:
        return 0.
    x,z = lane.center.T
    span = z[-1]-z[0]
    if span <= 0:
        return 0.
    side = np.sign(x[-1]-x[0])
    if np.any(side*np.diff(x) < -.008):
        return 0.
    slope = min(side*(edge[-1,0]-edge[0,0])/span for edge in (lane.left,lane.right))
    return float(side*np.clip((slope-.14)/.22,0,1))


def tightening_left(lane, turn):
    """Bounded steering lead when both borders bend more sharply ahead."""
    if (turn>=0 or lane.inferred or lane.confidence<.85 or lane.clearance<.16
            or abs(lane.error)>.11 or len(lane.center)<13):
        return 0.
    x=lane.center[:,0]
    if x[0]-x[-1]<.24 or np.max(np.diff(x))>.008:
        return 0.
    for edge in (lane.left,lane.right):
        if edge[-1,0]-edge[-5,0]>-.035:
            return 0.
    # Compare equal spans to distinguish tightening from constant heading.
    change=(x[-5]-x[-1])-(x[0]-x[4])
    return -min(4.,max(0.,(change-.018)*90))


def drift_lead(lane,turn,weights):
    """Only reinforce a visible turn when the forecast offset grows on its side."""
    if lane.inferred or lane.confidence<.85 or lane.clearance<=.08 or len(lane.center)<11:
        return 0.
    x,z = lane.center.T
    features = [lane.error,*np.interp([1,1.25,1.5,1.75,2],z,x),len(x)/23]
    drift = float(weights @ features)
    if drift*turn<=0 or lane.error*turn<0 or abs(drift)<.006:
        return 0.
    return float(np.clip(100*drift,-2,2))


def arc_margins(lane, wheels, cfg):
    """Signed distance from each side to circular paths, less body radius."""
    k = np.tan(np.deg2rad(cfg.lock)*(np.asarray(wheels)-50-cfg.trim)/50)[:,None]/cfg.wheelbase
    def gap(edge, sign):
        x,z = edge.T
        # Rationalized radial distance also works for straight motion (k=0).
        distance = (2*x-k*(x*x+z*z))/(1+np.hypot(1-k*x,k*z))
        return (sign*distance).min(axis=1)-cfg.body_radius
    return np.minimum(gap(lane.left,-1),gap(lane.right,1))


def protect_turn(lane, requested, cfg):
    """Ease excess lock if another arc gives more room on the tighter side."""
    if lane.inferred or len(lane.left)<5 or lane.confidence<.6:
        return requested
    straight = 50+cfg.trim
    # Test progressively less lock, never reverse the steering direction.
    wheels = np.linspace(requested,straight,65)
    margins = arc_margins(lane,wheels,cfg)
    reserve = .12*cfg.width
    if margins[0]>=reserve:
        return requested
    best = np.max(margins)
    if best<=margins[0]+.005:
        return requested
    return float(wheels[np.argmax(margins>=min(reserve,best-.003))])


def extend_observed_lane(lane, wide):
    """Preserve near observations. Accept only a continuous paired extension."""
    if (not lane or not wide or lane.inferred or wide.inferred
            or min(lane.confidence,wide.confidence)<.68 or lane.clearance<.10):
        return lane
    n=len(lane.left)
    if n<6 or len(wide.left)<n+3:
        return lane
    for a,b in ((lane.left,wide.left),(lane.right,wide.right)):
        if (np.max(abs(a-b[:n]))>.065 or abs(a[-1,0]-b[n,0])>.09
                or np.max(abs(np.diff(b[n-1:,0])))>.09):
            return lane
    def join(a,b):
        return np.vstack((a,b[n:]))
    return Lane(join(lane.left,wide.left),join(lane.right,wide.right),
                join(lane.center,wide.center),lane.confidence,lane.clearance,lane.error,False)


class Pilot:
    def __init__(self, cfg, model):
        self.drift_weights = None
        self.cfg = cfg.validate()
        self.detector = Detector(model,cfg)
        self.wide = (Detector(dict(model,grid_half=290),cfg)
                     if cfg.algorithm=='mpc' and cfg.extend_borders and model.get('paper_edges')
                     else None)
        self.last = None
        self.previous = Command()
        self.error = 0.
        self.bend_frames = 0
        self.preview = None
        self.preview_bias = 0.
        self.corner_bias = 0.
        self.corner_seen = None
        self.visual = None
        if cfg.algorithm=='visual':
            from visual_control import VisualSteering
            self.visual = VisualSteering()
        if model.get('estimated') and model.get('paper_edges') and cfg.algorithm in ('pursuit','visual'):
            self.preview = Ground(dict(model,grid_half=290))
            self.preview.z = np.linspace(self.detector.ground.z[-1],4.45,17)

    def update(self, frame, now, age=0.):
        c = self.cfg
        if age>=c.timeout or (self.last is not None and now-self.last>c.timeout):
            self.preview_bias = self.corner_bias = 0.
            self.corner_seen = None
            self.bend_frames = 0
            self.previous = Command()
            self.last = None
            self.error = 0.
            if self.visual is not None:
                self.visual.reset()

            for detector in (self.detector, self.wide):
                if detector is not None:
                    detector.previous = None
                    detector.last = -1e6
                    detector.paired = -1e6
                    detector.width = c.width

            return self.previous
        dt = .04 if self.last is None else max(.001,now-self.last)
        self.last = now
        lane = self.detector.detect(frame,now)
        effective = self.detector.ground.model
        if self.preview is not None and self.preview.model.get('lateral_scale',1.) != self.detector.lateral_scale:
            self.preview = Ground(dict(effective,grid_half=290))
            self.preview.z = np.linspace(self.detector.ground.z[-1],4.45,17)
            self.preview_bias = self.corner_bias = 0.
            self.corner_seen = None
            if self.visual is not None:
                self.visual.reset()
        if self.wide is not None and self.wide.ground.model.get('lateral_scale',1.) != self.detector.lateral_scale:
            self.wide = Detector(dict(effective,grid_half=290),c)
            self.wide.scale_locked = True
        if self.wide is not None:
            lane = extend_observed_lane(lane,self.wide.detect(frame,now))
        cmd = Command(lane)
        prev,self.previous = self.previous,cmd
        if lane is None or lane.confidence<c.threshold or lane.clearance<=0:
            self.preview_bias = self.corner_bias = 0.
            self.corner_seen = None
            self.bend_frames = 0
            if self.visual is not None:
                self.visual.reset()
            return cmd
        if self.visual is not None:
            self.visual.update(cmd,prev,self.detector.ground,self.preview,frame,c,now,dt)
            self.corner_bias = self.visual.bend
            return cmd
        if c.algorithm=='mpc':
            from corridor_mpc import plan
            result = plan(lane,c,prev,dt)
            if result is None:
                return cmd
            cmd.wheel,cmd.target,margin = result
            cmd.curvature = tan(radians(c.lock)*(cmd.wheel-50-c.trim)/50)/c.wheelbase
            risk = max(float(lane.inferred),abs(cmd.wheel-50-c.trim)/50,1-lane.confidence,
                       1-margin/(c.width/2-c.body_radius))
            desired = c.top-(c.top-c.corner)*min(1.,risk)
            cmd.speed = float(np.clip(desired,prev.speed-c.braking*dt,prev.speed+c.acceleration*dt))
            return cmd
        p = lane.center
        x,z = p.T
        curve = float(np.max(abs(2*x/(x*x+z*z))))
        risk = min(1.,max(curve*.55,abs(lane.error)/(.5*c.width),1-lane.confidence))
        radius = c.near+(c.far-c.near)*(1-risk)*(.35+.65*prev.speed/c.top)
        if (self.detector.ground.model.get('paper_edges') and len(p)>=8
                and not lane.inferred and lane.confidence>.65 and c.algorithm=='pursuit'):
            # Start unwinding lock when the far path doubles back toward
            # centre. Require sustained movement across multiple samples.
            side = np.sign(x[0])
            peak = int(np.argmax(side*x))
            # At a large offset the next bend can pull the target across
            # the vehicle before the near edge has cleared the body.
            if (c.anticipate_left and side<0 and len(x)>=11 and lane.confidence>.78
                    and lane.clearance>.065 and x[-1]-x[0]>.09
                    and np.all(np.diff(x[-6:])>0)
                    and lane.left[-1,0]-lane.left[-5,0]>.015
                    and lane.right[-1,0]-lane.right[-5,0]>.08):
                # Unwind left lock continuously through the S. Keep the
                # target on the near side while right clearance is small.
                cap = min(0.,(lane.clearance-.145)*1.6)
                k = np.flatnonzero(x<=cap)
                if len(k):
                    radius = min(hypot(x[k[-1]],z[k[-1]]),c.far+.22)
            elif abs(lane.error)>.24*c.width and side*x[-1]<0:
                radius = min(radius, hypot(x[3],z[3]))
            elif (side*(x[peak]-x[-1])>.12 and np.all(side*np.diff(x[-5:])<0)
                    and (peak>=2 or side*x[-1]<0)):
                radius = min(hypot(x[-1],z[-1]), c.far+.22)
        # Interpolate along the first crossing of the lookahead circle.
        distance = np.hypot(x,z)
        j = next((i for i,d in enumerate(distance) if d>=radius),len(p)-1)
        q = p[j]
        if j and distance[j]>=radius:
            a = p[j-1]
            v = q-a
            b = a@v
            q = a+v*((-b+np.sqrt(b*b+(v@v)*(radius**2-a@a)))/(v@v))
        cmd.target = tuple(q)
        error = q[0]/q[1]
        turn = atan(2*c.wheelbase*q[0]/(q@q))/radians(c.lock)
        if c.algorithm=='pd':
            turn = c.kp*error+c.kd*((error-self.error)/dt if prev.target else 0.)
        self.error = error
        gain = c.gain*(c.right_gain if turn>0 else 1.)
        # On sustained left arcs the physical steering can reach its
        # limit too late. Apply a bounded lead while both edges are
        # visible, before the outside edge starts closing rapidly.
        # A clipping inside edge can shorten the visible arc before the
        # turn tightens. Compare slopes over the measured span only.
        end = min(15,len(x)-1)
        if (self.detector.ground.model.get('paper_edges') and c.algorithm=='pursuit'
                and not lane.inferred and lane.confidence>=.85 and end>=10
                and abs(lane.error)<.15*c.width and lane.clearance>.25*c.width
                and turn<0 and np.all(np.diff(x[::5])<0)
                and x[-1]<=x[end] and x[0]-x[end]>.30*c.width*end/15
                and (end==15 or (np.all(np.diff(x)<=.005)
                     and lane.left[end,0]<lane.left[0,0]-.08
                     and lane.right[end,0]<lane.right[0,0]-.08))):
            self.bend_frames += 1
            strength = min(1., (x[0]-x[end]) / c.width * 75/end - 1.5)
            # Taper the correction instead of dropping it abruptly when
            # the measured offset oscillates around 10% of lane width.
            taper = min(1., (.15-abs(lane.error)/c.width)/.05)
            lead = .16*strength*taper*min(1.,max(0,self.bend_frames-3)/5)
            if self.drift_weights is not None and self.bend_frames>=12 and len(x)<=18:
                lead += .10*strength*taper*min(1.,(self.bend_frames-12)/6)
            gain *= 1 + lead
        else:
            self.bend_frames = 0
        far_rows = (list(self.preview.stripes(frame)) if self.preview is not None
                    and frame is not None and not lane.inferred
                    and len(x)==len(self.detector.ground.z) and lane.confidence>=.85
                    else None)
        if (far_rows is not None and not lane.inferred
                and len(x)==len(self.detector.ground.z) and lane.confidence>.9
                and lane.clearance>.10 and abs(x[0])<.13 and abs(x[-1]-x[0])<.16):
            bias = bend_preview(far_rows,x[-1],c.width)
            # Intervene only if near pursuit is pulling away from the
            # upcoming bend. Never add lock to an established turn.
            if bias*turn>=0 or abs(q[0])>.09:
                bias = 0.
            self.preview_bias = .82*self.preview_bias+.18*bias
        else:
            self.preview_bias = (.8*self.preview_bias if not lane.inferred
                                 and turn*self.preview_bias>0 and lane.confidence>.8 else 0.)
        # Physical paper course only. Far evidence can add anticipation
        # while near tracking remains verified. Never arm or continue on
        # an unverified lane just because an earlier bend was visible.
        corner_active = (c.bend_approach and self.preview is not None and frame is not None)
        if corner_active:
            cue = witnessed_corner(far_rows,lane,c.width) if far_rows is not None else None
            if cue is not None and abs(cue)>.08:
                self.corner_seen = now
                if cue*self.corner_bias<0:
                    self.corner_bias = 0.
                self.corner_bias += .35*(cue-self.corner_bias)
            elif cue is not None:
                self.corner_bias *= .88
            elif self.corner_seen is None or now-self.corner_seen>.55:
                self.corner_bias *= .72
            if turn*self.corner_bias<0 and abs(turn)>.12:
                self.corner_bias = 0.
                self.corner_seen = None
            if abs(self.corner_bias)<.015:
                self.corner_bias = 0.
        else:
            self.corner_bias = 0.
        corner_lead = (14*self.corner_bias if corner_active and not lane.inferred
                       and lane.confidence>=.78 and lane.clearance>.10 else 0.)
        lead = 0.
        if self.drift_weights is not None and c.algorithm=='pursuit':
            lead = drift_lead(lane,turn,self.drift_weights)
        if (c.anticipate_left and self.preview is not None and self.bend_frames>=4):
            lead = max(-4.,lead+tightening_left(lane,turn))
        approach = c.bend_approach and c.algorithm=='pursuit'
        demand = bend_demand(lane) if approach else 0.
        if demand*turn>0 and lane.clearance>.16 and abs(lane.error)<.11:
            # Bound the combined correction even with drift compensation.
            lead = float(np.clip(lead+3*demand,-4,4))
        delta = c.trim+50*gain*turn+12*self.preview_bias+lead+corner_lead+50-prev.wheel
        if c.protect_borders and c.algorithm=='pursuit':
            requested = float(np.clip(prev.wheel+delta,0,100))
            protected = protect_turn(lane,requested,c)
            if protected!=requested:
                delta = protected-prev.wheel
        cmd.wheel = float(np.clip(prev.wheel+np.clip(c.smoothing*delta,-c.rate*dt,c.rate*dt),0,100))
        cmd.curvature = tan(radians(c.lock)*(cmd.wheel-50-c.trim)/50)/c.wheelbase
        steering_load = abs(cmd.wheel-50)/50
        if approach:
            # Trim shifts straight ahead and leaves unequal travel to each stop.
            center = 50+c.trim
            travel = center if cmd.wheel<center else 100-center
            steering_load = max(abs(cmd.wheel-center)/travel,abs(demand))
        load = max(risk,steering_load,1-lane.clearance/(c.width/2-c.body_radius),
                   1-lane.confidence, min(1.,(age+c.radio_delay)/c.timeout))
        if corner_active:
            # Approach the minimum validated motor command before the
            # curve; a partially visible/inferred corridor is never fast.
            load = max(load, min(1.,1.8*abs(self.corner_bias)),
                       .90 if lane.inferred or len(p)<17 else 0.)
        desired = c.top-(c.top-c.corner)*min(1.,load)
        cmd.speed = float(np.clip(desired,prev.speed-c.braking*dt,prev.speed+c.acceleration*dt))
        return cmd
