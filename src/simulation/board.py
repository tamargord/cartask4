"""Procedural poster-board FPV environment; no third-party track images or code.

The plant is an explicitly hypothetical model, not a physical calibration.
Only rendered images and commands cross the CarBackend boundary.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np

from src.core import CarBackend, CarModelConfig, DriveCommand, FramePacket, VideoMeta
from src.simulation.backends import _simulate_rtsp_yuv420_and_glare


@dataclass(frozen=True)
class Board:
    straight: float
    radius: float
    lane: float
    road: tuple[int, int, int]

    @property
    def length(self):
        return 2*self.straight + 2*math.pi*self.radius

    def coordinates(self, x, y):
        # Stadium with straight horizontal segments and circular ends.
        t = np.clip(x, 0., self.straight)
        offset = np.hypot(x-t, y)-self.radius
        right = self.straight+self.radius*(np.arctan2(y,x-self.straight)+math.pi/2)
        left = 2*self.straight+math.pi*self.radius+self.radius*((np.arctan2(y,x)-math.pi/2)%(2*math.pi))
        along = np.where(x < 0, left, np.where(x > self.straight, right,
                        np.where(y < 0, x, 2*self.straight+math.pi*self.radius-x)))
        return along%self.length, offset


BOARDS = {
    "pink_70x100": Board(.48,.18,.16,(160,105,220)),
    "white_70x100": Board(.48,.20,.16,(220,224,228)),
    "white_45x130": Board(.92,.12,.14,(220,224,228)),
}


class BoardSimBackend(CarBackend):
    FPS=25
    W,H=640,360
    BODY_RADIUS=.036  # conservative hypothetical footprint in metres

    def __init__(self, track_name="pink_70x100", *, direction="cw", duration_s=60.,
                 car_model=None, rtsp_fidelity=False, window_glare=False,
                 seed=0, randomize=False):
        if track_name not in BOARDS or direction not in ("cw","ccw"):
            raise ValueError("Unknown procedural track or direction")
        if not math.isfinite(duration_s) or duration_s<=0:
            raise ValueError("Duration must be positive")
        self.board=BOARDS[track_name]
        self.name=track_name
        self.direction=direction
        self.frames=int(round(duration_s*self.FPS))
        self.cm=car_model or CarModelConfig()
        self.rtsp=rtsp_fidelity
        self.glare=window_glare
        self.seed=seed
        self.randomize=randomize

    def open(self):
        b=self.board
        self.rng=np.random.default_rng(self.seed)
        self.x=b.straight/2
        # bottom straight heading +x -> counter-clockwise in a y-up world.
        self.y=b.radius if self.direction=="cw" else -b.radius
        self.yaw=0.0
        if self.randomize:
            self.y+=float(self.rng.uniform(-.008,.008))
            self.yaw+=float(self.rng.uniform(-.05,.05))
        self.v=self.lock=0.
        self.idx=0;self.time=0.;self.progress=0.
        self.laps=[];self.previous=float(b.coordinates(self.x,self.y)[0])
        self.min_clearance=math.inf;self.total_error=0.;self.max_error=0.;self.samples=0
        self.departed=False;self.stopped=False
        self.pending=deque([DriveCommand.stop()]*round(self.cm.latency_s*self.FPS))
        # Texture generated analytically from the lane layout and a neutral floor.
        self.ppm=700;self.margin=.65
        xx,yy=np.meshgrid(np.arange(round((b.straight+2*self.margin)*self.ppm))/self.ppm-self.margin,
                          np.arange(round(2*self.margin*self.ppm))/self.ppm-self.margin)
        s,off=b.coordinates(xx,yy)
        lane=np.abs(off)<=b.lane/2+.007
        edge=np.abs(np.abs(off)-b.lane/2)<.0028
        spacing=b.length/max(1,round(b.length/.09))
        dash=(s%spacing<.045)&(np.abs(off)<.0028)
        self.tex=np.full((*xx.shape,3),(121,125,130),dtype=np.uint8)
        self.tex[lane]=b.road
        self.tex[edge|dash]=(24,22,25)
        # Ideal pinhole; low optical axis and wide field of view.
        r,c=np.indices((self.H,self.W),dtype=np.float32)
        f=self.W*.39
        down=(r-self.H*.48)/f
        self.ground=down>.016
        dist=.048/np.maximum(down,.016)
        self.forward=dist+.025
        self.right=dist*(c-(self.W-1)/2)/f

    def read_frame(self):
        if self.idx>=self.frames or self.departed or self.stopped:
            return None
        co,si=math.cos(self.yaw),math.sin(self.yaw)
        wx=self.x+self.forward*co+self.right*si
        wy=self.y+self.forward*si-self.right*co
        frame=cv2.remap(self.tex, ((wx+self.margin)*self.ppm).astype(np.float32),
                       ((wy+self.margin)*self.ppm).astype(np.float32),cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_CONSTANT,borderValue=(121,125,130))
        frame[~self.ground]=(155,158,164)
        if self.randomize:
            frame=np.clip(frame.astype(np.float32)*self.rng.uniform(.92,1.08)
                          +self.rng.normal(0,1.5,frame.shape[:2])[:,:,None],0,255).astype(np.uint8)
        if self.rtsp or self.glare:
            frame=_simulate_rtsp_yuv420_and_glare(frame,glare=self.glare)
        packet=FramePacket(self.time,self.idx,frame)
        self.idx+=1
        return packet

    def send_command(self,command):
        if self.departed or self.stopped:
            return
        self.pending.append(command.clamped())
        cmd=self.pending.popleft()
        cm=self.cm
        target_lock=(cmd.wheel-50)/50
        # Quantized command, normalized within the configured motor range.
        span=max(1,cm.max_throttle_byte-cm.min_throttle_byte)
        raw=round(cm.min_throttle_byte+span*cmd.speed/100)
        gross=cm.max_speed_mps*(raw-cm.min_throttle_byte)/span if cmd.speed>0 else 0.
        dt=1/(self.FPS*4)
        for _ in range(4):
            self.lock+=(target_lock-self.lock)*min(1,dt/max(.001,cm.steer_tau_s))
            target=max(0.,gross-cm.static_drag_mps-cm.steer_drag_mps*abs(self.lock))
            self.v+=(target-self.v)*min(1,dt/max(.001,cm.speed_tau_s))
            k=cm.curvature_right if self.lock>=0 else cm.curvature_left
            rotation=-self.v*k*self.lock*dt
            mid=self.yaw+rotation/2
            self.x+=self.v*dt*math.cos(mid);self.y+=self.v*dt*math.sin(mid)
            self.yaw+=rotation;self.time+=dt
            along,offset=self.board.coordinates(self.x,self.y)
            offset=abs(float(offset))
            clearance=self.board.lane/2-offset-self.BODY_RADIUS
            self.min_clearance=min(self.min_clearance,clearance)
            self.total_error+=offset;self.max_error=max(self.max_error,offset);self.samples+=1
            if clearance<0:
                self.departed=True
                break
            length=self.board.length
            delta=(float(along)-self.previous+length/2)%length-length/2
            self.previous=float(along)
            self.progress+=delta if self.direction=="ccw" else -delta
            if self.progress>=(len(self.laps)+1)*length:
                self.laps.append(self.time)

    def emergency_stop(self):
        self.pending.clear()
        self.v=0.;self.stopped=True

    def metadata(self):
        return VideoMeta(self.W,self.H,self.FPS,self.frames)

    def close(self):
        self.emergency_stop()

    def report(self):
        return dict(source="procedural_board_sim",track=self.name,direction=self.direction,
                    sim_time_s=round(self.time,2),laps_completed=len(self.laps),
                    progress_laps=round(max(0,self.progress/self.board.length),2),
                    first_lap_s=round(self.laps[0],2) if self.laps else None,
                    best_lap_s=round(min(np.diff([0.,*self.laps])),2) if self.laps else None,
                    off_track_events=int(self.departed),
                    min_clearance_cm=round(100*self.min_clearance,2) if self.samples else None,
                    mean_cte_mm=round(1000*self.total_error/max(1,self.samples),1),
                    max_cte_mm=round(1000*self.max_error,1),
                    failure_reason="footprint_left_lane" if self.departed else None,
                    model="hypothetical_unvalidated")
