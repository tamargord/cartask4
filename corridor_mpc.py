"""Sampled spatial model predictive control. All lengths use camera ground units."""
import numpy as np

# Two steering setpoints spanning the full actuator range, both directions.
FIRST, SECOND = np.meshgrid(np.linspace(0,100,21), np.linspace(0,100,11))
FIRST, SECOND = FIRST.reshape(-1,1), SECOND.reshape(-1,1)

def plan(lane, cfg, previous, dt):
    if (lane.inferred and not previous.speed) or len(lane.left)<4:
        return None
    left,right = lane.left,lane.right
    z = left[:,1]
    if (not np.isfinite([left,right]).all() or np.any(np.diff(z)<=0)
            or not np.allclose(z,right[:,1]) or z[0]<=0):
        return None
    # Limit the horizon on tight bends where forward distance stops being
    # monotonic. Include the first visible cross-section even on the RC camera.
    end = min(z[-1], max(z[0]*1.35,cfg.far))
    stations = np.linspace(z[0],end,15)
    lo,hi = [np.interp(stations,z,e[:,0]) for e in (left,right)]
    if np.any(hi-lo<=2*cfg.body_radius):
        return None
    start = previous.wheel if previous.speed else 50+cfg.trim
    step = cfg.rate*min(dt,.08)
    first = start+np.clip(FIRST-start,-step,step)
    # Roll out steering slew in distance coordinates. The speed scale is
    # the simulator's nominal upper speed, not measured physical odometry.
    dz = end/20
    slew = cfg.rate*dz/(1.8*cfg.top/100)
    i = np.arange(20)
    pre = first+np.clip(FIRST-first,-i*slew,i*slew)
    mid = pre[:,9:10]
    wheel = np.where(i<10,pre,mid+np.clip(SECOND-mid,-(i-9).clip(0)*slew,(i-9).clip(0)*slew))
    k = np.tan(np.deg2rad(cfg.lock)*(wheel-50-cfg.trim)/50)/cfg.wheelbase
    # Bicycle model: d(sin heading)/dz = curvature, dx/dz = tan heading.
    sine = np.cumsum(k*dz,axis=1)
    valid = np.max(abs(sine),axis=1)<.96
    s = np.clip(sine-.5*k*dz,-.96,.96)
    x = np.cumsum(dz*s/np.sqrt(1-s*s),axis=1)
    idx = stations/dz-1
    j = np.clip(idx.astype(int),0,18)
    paths = x[:,j]+(x[:,j+1]-x[:,j])*(idx-j)
    # Signed perpendicular gap to each border segment at sampled sections.
    margins = np.minimum((paths-lo)/np.hypot(1,np.gradient(lo,stations)),
                         (hi-paths)/np.hypot(1,np.gradient(hi,stations)))-cfg.body_radius
    worst = margins.min(axis=1)
    feasible = valid & (worst>(.10 if lane.inferred else .025)*cfg.width)
    if not feasible.any():
        return None
    # Favor the worst clearance, then mean clearance and smooth inputs.
    score = worst+.35*margins.mean(axis=1)-cfg.width*(.035*abs(FIRST[:,0]-start)
            +.018*abs(SECOND[:,0]-FIRST[:,0]))/100
    best = np.argmax(np.where(feasible,score,-np.inf))
    return float(first[best,0]),(float(paths[best,-1]),float(end)),float(worst[best])

