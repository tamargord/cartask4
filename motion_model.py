"""Optional measured RC motion model. No network or vehicle access."""
from dataclasses import asdict, dataclass
from pathlib import Path
import json
import math

import numpy as np


@dataclass(frozen=True)
class Motion:
    left_mm: float
    right_mm: float
    slow_mm_s: float
    fast_mm_s: float
    lag_ms: float
    body_mm: float
    length_mm: float
    trim: float

    @classmethod
    def parse(cls, data):
        m = cls(**{name: float(data[name]) for name in cls.__annotations__})
        if not all(math.isfinite(x) for x in asdict(m).values()):
            raise ValueError('Use finite measurements.')
        if not (10 <= m.body_mm <= m.length_mm <= 1000 and
                m.body_mm/2 < min(m.left_mm,m.right_mm) and
                max(m.left_mm,m.right_mm) <= 5000):
            raise ValueError('Check the car dimensions and turning radii in mm.')
        if not (0 < m.slow_mm_s <= m.fast_mm_s <= 5000 and
                0 <= m.lag_ms <= 500 and abs(m.trim)<=20):
            raise ValueError('Check speeds, delay and steering trim.')
        return m

    def save(self):
        path = Path('motion.local.json')
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps(asdict(self),indent=2,allow_nan=False))
        temp.replace(path)

    @staticmethod
    def load():
        path = Path('motion.local.json')
        return Motion.parse(json.loads(path.read_text())) if path.exists() else None

    def plan(self, cfg, prev, dt, k, demand, speed, scale, clearance):
        """Compare feasible wheel and speed pairs against the current fitted arc.

        Units are lane-model units per mm. A box is evaluated at the four
        corners and the side midpoints. All candidates stay under the speed
        proposed by the image controller. This is a local estimate only.
        """
        center = 50+self.trim
        old = prev.wheel if prev.speed else center
        left = self.left_mm*scale
        right = self.right_mm*scale
        target = center+np.clip(demand*(left if demand<0 else right),-1,1)*(
            center if demand<0 else 100-center)
        step = cfg.rate*min(dt,.08)
        choices = np.clip([target,center,old,old-step,old+step],max(0,old-step),min(100,old+step))
        wheels = np.tile(choices,2)
        speeds = np.repeat([speed,min(speed,cfg.corner)],len(choices))

        def velocity(commands):
            fraction = np.clip((commands-cfg.corner)/max(1,cfg.top-cfg.corner),0,1)
            levels = cfg.throttle_max-cfg.throttle_min
            fraction = np.rint(fraction*levels)/max(levels,1)
            return np.where(commands>0,scale*(self.slow_mm_s+fraction*(self.fast_mm_s-self.slow_mm_s)),0.)

        # The previous command remains in force during camera and radio delay.
        t = np.arange(1,17)*.04
        delayed = t<=self.lag_ms*.001
        steer = np.where(delayed,old,wheels[:,None])
        ds = .04*velocity(np.where(delayed,prev.speed,speeds[:,None]))
        curvature = (steer-center)/np.where(steer<center,center*left,(100-center)*right)
        delta = ds*curvature
        heading = np.cumsum(delta,axis=1)
        x = np.cumsum(ds*np.sin(heading-delta/2),axis=1)
        z = np.cumsum(ds*np.cos(heading-delta/2),axis=1)
        # Signed radial error of a circular arc, stable at zero curvature.
        def error(x,z):
            return (2*x-k*(x*x+z*z))/(1+np.hypot(1-k*x,k*z))

        ahead = np.array([-1,0,1,-1,0,1])*self.length_mm*scale/2
        side = np.array([-1,-1,-1,1,1,1])*self.body_mm*scale/2
        si,co = np.sin(heading[:,:,None]),np.cos(heading[:,:,None])
        body = error(x[:,:,None]+ahead*si+side*co,z[:,:,None]+ahead*co-side*si)
        margin = min(cfg.width/2,clearance+cfg.body_radius)-np.max(abs(body),axis=(1,2))
        cost = (np.mean(abs(error(x,z)),axis=1)+.001*abs(wheels-target)
                +.0002*abs(wheels-old)+.04*(speed-speeds)/cfg.top
                +2*np.maximum(.035-margin,0))
        cost[margin<=0] = np.inf
        i = int(cost.argmin())
        if not np.isfinite(cost[i]):
            return center,0.,float(margin.max())
        return float(wheels[i]),float(speeds[i]),float(margin[i])
