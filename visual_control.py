"""Experimental image-space steering for the real marked paper course.

The existing detector still verifies the corridor and provides its observed
pixel positions. Steering is calculated from image offsets and slopes,
not from assumed wheelbase, steering lock or metric lookahead. This does
not replace the independent lane-loss / camera-age safety checks.
"""
import numpy as np


def slope(points):
    """Normalized image x displacement per upward image height."""
    if len(points)<4:
        return 0.
    n=max(2,len(points)//4)
    a,b=points[:n].mean(axis=0),points[-n:].mean(axis=0)
    rise=a[1]-b[1]
    return float((b[0]-a[0])/rise) if rise>.012 else 0.


def visual_bend(near, far, witness):
    """Only use far guide heading when independently corroborated."""
    if witness is None or abs(witness)<.08 or len(far)<4:
        return None
    heading=slope(far)
    # Reject guides that reverse direction or fail to move away from the
    # end of the verified near path. A single far blob cannot turn the car.
    direction=np.sign(witness)
    if direction*heading<.09 or direction*(far[-2:,0].mean()-near[-1,0])<.006:
        return None
    # Far image heading can appear shallow under perspective even when the
    # independently tracked border/guide displacement already shows a bend.
    # Use both signals, but never accept a heading with the wrong sign.
    return float(direction*min(1., max(.66*abs(heading), abs(witness))))


class VisualSteering:
    def __init__(self):
        self.reset()

    def reset(self):
        self.bend=0.
        self.last_seen=None

    def update(self,cmd,previous,ground,far_ground,frame,cfg,now,dt):
        from autonomy import corner_observations, witnessed_corner
        lane=cmd.lane
        if frame is None or lane is None or lane.confidence<cfg.threshold or lane.clearance<=0:
            self.reset()
            return
        # A guessed corridor is useful for display, not for continuing a
        # physical turn. In the third run, the inferred midpoint jumped
        # across the guide and requested the opposite steering direction.
        # Do not drive on that transition; the race watchdog stops the car.
        if lane.inferred:
            self.reset()
            return
        h,w=frame.shape[:2]
        scale=np.array([w,h],float)
        points=ground.project(lane.center)/scale
        if not np.isfinite(points).all() or len(points)<5:
            self.reset()
            return
        # Use multiple near samples, not the center of one dash.
        n=max(3,len(points)//3)
        near_x=float(np.median(points[:n,0]))
        heading=slope(points)
        near_turn=float(np.clip((near_x-.5)*105+heading*6,-18,18))
        far=np.empty((0,2))
        cue=None
        far_cue=None
        if far_ground is not None and not lane.inferred and len(points)==23 and lane.confidence>=.85:
            rows=list(far_ground.stripes(frame))
            evidence=corner_observations(rows,lane,cfg.width)
            if evidence is not None:
                _,_,guide=evidence
                # Ground.stripes samples 23 evenly spaced depths. Project
                # only independently associated guide observations to pixels.
                depths=np.linspace(far_ground.z[0],far_ground.z[-1],len(rows))
                far=far_ground.project(np.column_stack((guide[:,1],depths[guide[:,0].astype(int)])))/scale
                far_cue=visual_bend(points,far,witnessed_corner(rows,lane,cfg.width))
                cue=far_cue
        # When the far path has approached the near view, the observed
        # near heading also supplies a visual cue. Require both borders to
        # agree on turning direction, not just a jump in a dashed mark.
        if not lane.inferred and lane.confidence>=.80 and len(points)>=10:
            tail=points[len(points)//3:]
            htail=slope(tail)
            hl=slope(ground.project(lane.left[len(points)//3:])/scale)
            hr=slope(ground.project(lane.right[len(points)//3:])/scale)
            if abs(htail)>.24 and min(htail*hl,htail*hr)>.018:
                local=float(np.sign(htail)*np.clip((abs(htail)-.24)/.62,0,1))
                if cue is None or abs(local)>abs(cue) and local*cue>0:
                    cue=local
        if cue is not None and abs(cue)>.08:
            self.last_seen=now
            if self.bend*cue<0:
                self.bend=0.
            self.bend += .45*(cue-self.bend)
        elif self.last_seen is not None and now-self.last_seen<=.65:
            # The far mark can leave the lookahead just as the car enters
            # the curve. Preserve a recently verified turn when the
            # independently tracked near path is not turning back.
            if self.bend*heading>=0 and abs(heading)>.08:
                self.bend *= .98
            else:
                self.bend *= .94
        else:
            self.bend *= .77
        if abs(self.bend)<.02:
            self.bend=0.
        if (abs(near_x-.5)>.11 and (near_x-.5)*self.bend<0
                and (self.bend*heading<=0 or lane.clearance<.10)):
            self.bend=0.
            self.last_seen=None
        neutral=50+cfg.trim
        travel=neutral if self.bend<0 else 100-neutral
        # Strong verified curve may use most, but not all, available stroke.
        # Keep the existing lane-confidence, clearance and watchdog checks.
        reserve=float(np.clip((lane.clearance-.04)/.10,0,1))
        lead=.98*travel*self.bend*reserve
        # As the turn reaches the near image, its heading is a stronger
        # correction than the lateral offset alone. A curved centre can
        # temporarily start on the opposite side of the image.
        if abs(self.bend)>.5 and self.bend*heading>0:
            near_turn=float(np.clip((near_x-.5)*105+heading*16,-18,18))
        requested=float(np.clip(neutral+near_turn+lead,.03*neutral,100-.03*(100-neutral)))
        delta=np.clip(cfg.smoothing*(requested-previous.wheel),-cfg.rate*dt,cfg.rate*dt)
        cmd.wheel=float(np.clip(previous.wheel+delta,0,100))
        # Deliberately limit experimental hardware mode to the existing
        # lowest moving motor level, until response has been measured.
        cmd.speed=float(np.clip(cfg.corner,previous.speed-cfg.braking*dt,previous.speed+cfg.acceleration*dt))
        cmd.target=tuple(lane.center[-1])
        # Show the observed image guide, NOT a predicted metric arc.
        trace=np.vstack((points,far)) if far_cue is not None and len(far) and np.isfinite(far).all() else points
        cmd.visual_path=tuple(tuple(map(float,p)) for p in trace)
