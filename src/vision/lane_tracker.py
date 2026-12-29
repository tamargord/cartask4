"""Independent image-space lane detector, based on our earlier overlay prototype.

Uses connected ink components and robust pixel-space polynomial fits, not the
previous dash/rail ground-plane implementation. No simulator pose input.
"""
from __future__ import annotations

from dataclasses import replace
import math

import cv2
import numpy as np

from src.core import CameraConfig, FramePacket, LaneObservation, SurfacePolarity, TrackingState, VisionConfig


class ContrastLaneTracker:
    def __init__(self, vision_cfg: VisionConfig, camera_cfg: CameraConfig):
        self.cfg = vision_cfg
        self.camera = camera_cfg
        self.reset()

    def reset(self):
        self.previous = None
        self.misses = 0
        self.surface = None
        self.last_time = None

    def _miss(self, note):
        self.misses += 1
        if self.previous is not None and self.misses <= self.cfg.max_hold_frames:
            return replace(self.previous, state=TrackingState.HOLDING,
                           confidence=self.previous.confidence * self.cfg.hold_decay**self.misses,
                           center_pixels=(), target_pixel=None, dash_count=0, note=note)
        self.previous = None
        return LaneObservation(TrackingState.LOST, note=note)

    def detect(self, packet: FramePacket):
        frame=packet.image
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3 or min(frame.shape[:2])<32:
            return self._miss("invalid_image")
        h,w=frame.shape[:2]
        sw=self.cfg.work_width
        sh=round(sw*h/w)
        img=cv2.resize(frame,(sw,sh),interpolation=cv2.INTER_AREA)
        lo=max(0,round(sh*self.cfg.roi_top))
        hi=min(sh,round(sh*self.cfg.roi_bottom))
        if hi-lo<10:
            return self._miss("invalid_roi")
        road=img[lo:hi]
        rh=road.shape[0]
        gray=cv2.cvtColor(road,cv2.COLOR_BGR2GRAY)
        background=float(np.median(gray))
        mode=self.cfg.polarity_mode
        light_ink=mode=="light_on_dark" or (mode=="auto" and background<90)
        pol=SurfacePolarity.LIGHT_ON_DARK if light_ink else SurfacePolarity.DARK_ON_LIGHT
        # Reject an abrupt change away from an established chromatic surface.
        lab=cv2.cvtColor(road,cv2.COLOR_BGR2LAB)
        patch=lab[round(.60*rh):,round(.25*sw):round(.75*sw),1:].reshape(-1,2)
        color=np.median(patch,axis=0)
        if self.cfg.road_color_gate and self.surface is not None:
            if np.linalg.norm(self.surface-[128,128])>13 and np.linalg.norm(color-self.surface)>max(14,self.cfg.road_color_tolerance*.40):
                return self._miss("surface_changed")
        blur=cv2.GaussianBlur(gray,(0,0),5)
        contrast=cv2.subtract(gray,blur) if light_ink else cv2.subtract(blur,gray)
        diff=(gray.astype(float)-background) if light_ink else (background-gray.astype(float))
        mask=((diff>max(15,self.cfg.contrast_threshold*.70)) & (contrast>max(7,self.cfg.contrast_threshold*.36))).astype(np.uint8)
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        n,labels,stats,centers=cv2.connectedComponentsWithStats(mask,8)
        dashes=[];rails=[]
        for i in range(1,n):
            x,y,bw,bh,area=map(int,stats[i])
            if area<max(3,self.cfg.min_blob_area*.42):
                continue
            cx,cy=map(float,centers[i])
            if bw>sw*.20 or bh>rh*.47 or (max(bw,bh)>7*max(1,min(bw,bh)) and area>20):
                yy,xx=np.where(labels==i)
                if len(xx)>10:
                    rails.append((cx,cy,xx,yy))
                continue
            if bw>sw*.16 or bh>rh*.46 or area>self.cfg.max_blob_area or area<.14*bw*bh:
                continue
            dashes.append((cx,cy,area))
        # Rank a collection of candidate paths by agreement with the local
        # centre and continuity from the previous directly observed frame.
        # Unlike ground-plane chaining, all distances here are image pixels.
        ref=sw/2
        if self.previous is not None:
            ref+=self.previous.lateral_error*sw*.25
        best=[];best_score=-math.inf
        for seed in dashes:
            if seed[1]<rh*.20:
                continue
            trail=[seed]
            remain=[p for p in dashes if p!=seed]
            while remain and len(trail)<12:
                x,y,_=trail[-1]
                if len(trail)>1:
                    px,py,_=trail[-2]
                    vx,vy=x-px,y-py
                else:
                    vx,vy=0.,-1.
                candidates=[]
                for p in remain:
                    dx,dy=p[0]-x,p[1]-y
                    dist=math.hypot(dx,dy)
                    if not 3<dist<max(25,sw*.28) or dy>rh*.08:
                        continue
                    agreement=(dx*vx+dy*vy)/max(1e-6,dist*math.hypot(vx,vy))
                    if agreement<-.12:
                        continue
                    candidates.append((dist-18*agreement,p))
                if not candidates: break
                _,p=min(candidates,key=lambda z:z[0])
                trail.append(p);remain.remove(p)
            score=14*len(trail)+.15*seed[1]-.34*abs(seed[0]-ref)
            if score>best_score:
                best_score=score;best=trail
        # When dashes are temporarily absent, only two independently
        # observed connected rails may define a corridor. Require several
        # rows with both sides; a lone rail never verifies the center.
        paired=False
        if len(best)<2 and self.cfg.border_fallback and len(rails)>=2:
            midpoints=[]
            for row in np.linspace(rh*.88,rh*.25,10):
                hits=[]
                for i,(_,_,xx,yy) in enumerate(rails):
                    vals=xx[np.abs(yy-row)<=2]
                    if len(vals):
                        hits.append((float(np.median(vals)),i))
                pairs=[((l+r)/2,l,r) for l,i in hits for r,j in hits 
                       if i!=j and l<r and sw*.10<r-l<sw*.96]
                if not pairs:
                    continue
                mid,l,r=min(pairs,key=lambda p:abs(p[0]-(midpoints[-1][0] if midpoints else ref)))
                if abs(mid-(midpoints[-1][0] if midpoints else ref))>sw*.20:
                    continue
                midpoints.append((mid,row))
            if len(midpoints)>=3:
                pts=np.asarray(midpoints,dtype=float)
                paired=True
        if not paired:
            if len(best)<2:
                return self._miss("insufficient_dash_evidence")
            pts=np.array([(p[0],p[1]) for p in best],dtype=float)
        # Estimate the centre in a short forward window, rather than letting
        # distant dashes near the horizon dominate the imminent steering.
        y_world=pts[:,1]+lo
        drop=np.maximum(2.,y_world-self.camera.horizon_ratio*sh)
        z=.048*self.camera.focal_ratio*sw/drop
        x=.048*(pts[:,0]-sw*.5)/drop
        order=np.argsort(z)
        z=z[order];x=x[order]
        near_i=int(np.argmin(abs(z-.075)))
        far_i=int(np.argmin(abs(z-.15)))
        near_x=float(pts[order[near_i],0])
        err=float(np.clip(x[near_i]/.075,-1.3,1.3))
        heading=float(np.clip((x[far_i]-x[near_i])/.12,-1.,1.))
        if self.previous is not None:
            a=min(1.,max(0.,self.cfg.ema_alpha))
            err=a*err+(1-a)*self.previous.lateral_error
            heading=a*heading+(1-a)*self.previous.preview_heading
        # Use the course's selected polarity and learn road chroma only
        # from frames with more than one consistent guide component.
        self.surface=color if self.surface is None else self.surface*.90+color*.10
        self.misses=0
        def px(x,y):
            return (int(np.clip(round(x*w/sw),0,w-1)),int(np.clip(round((y+lo)*h/sh),0,h-1)))
        center=tuple(px(x,y) for x,y in pts)
        left=[];right=[]
        for cx,cy,xx,yy in rails:
            order=np.argsort(yy)[::max(1,len(yy)//16)]
            target=left if cx<near_x else right
            target.extend(px(xx[k],yy[k]) for k in order)
        obs=LaneObservation(TrackingState.TRACKING,lateral_error=err,preview_heading=heading,
                            curvature=heading*.65,preview_turn=abs(heading),
                            confidence=.62 if paired else min(.95,.42+.10*len(best)),polarity=pol,
                            center_pixels=center,left_border_pixels=tuple(left),
                            right_border_pixels=tuple(right),target_pixel=center[min(2,len(center)-1)],
                            dash_count=0 if paired else len(best),note="paired_rails" if paired else "image_dash_chain")
        self.previous=obs
        return obs
