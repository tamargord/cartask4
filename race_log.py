"""Synchronized video and telemetry for the image-only race runner."""
import csv
import json
from datetime import datetime
from pathlib import Path
from queue import Queue, Full
from threading import Thread
import cv2
import numpy as np


def draw(frame, cmd, ground, elapsed, laps, latency, fps, *, labels=True):
    img = frame.copy()
    h,w = img.shape[:2]
    def line(coords,color,thickness=3):
        pts = ground.project(coords)
        if np.isfinite(pts).all():
            cv2.polylines(img,[np.clip(pts,-10000,10000).astype(np.int32)],False,color,thickness,cv2.LINE_AA)
    lane = cmd.lane
    if lane:
        line(lane.left,(255,100,20))
        line(lane.right,(45,220,45))
        line(lane.center,(0,245,255))
    if cmd.visual_path:
        pts=np.asarray(cmd.visual_path)*[w,h]
        if np.isfinite(pts).all():
            pts=np.clip(pts,-10000,10000).astype(np.int32)
            cv2.polylines(img,[pts],False,(245,155,245),3,cv2.LINE_AA)
            cv2.circle(img,tuple(pts[-1]),7,(0,0,255),-1,cv2.LINE_AA)
    elif cmd.target:
        k = cmd.curvature
        s = np.linspace(ground.first*.8,ground.z[-1]*1.1,60)
        if abs(k)>.0001:
            s = s[abs(k*s)<1.45]
            xy = np.column_stack(((1-np.cos(k*s))/k,np.sin(k*s)/k))
        else:
            xy = np.column_stack((s*0,s))
        xy = xy[xy[:,1]>.75*ground.first]
        if len(xy)>1:
            line(xy,(245,155,245),2)
        pt = tuple(ground.project([cmd.target])[0].astype(int))
        cv2.circle(img,pt,7,(0,0,255),-1,cv2.LINE_AA)
    if not labels:
        return img
    direction = 'LEFT' if cmd.wheel<49 else 'RIGHT' if cmd.wheel>51 else 'STRAIGHT'
    conf = lane.confidence if lane else 0.
    labels = [f'{elapsed:05.1f}s   laps {laps if laps is not None else "--"}   {fps:.1f} fps   processing {latency*1000:.1f} ms',
              f'{direction} {cmd.wheel:.0f}%   speed {cmd.speed:.0f}%   confidence {conf:.0%}'+
              ('   inferred' if lane and lane.inferred else '')]
    for i,label in enumerate(labels):
        pos = (12,round((24+i*24)*w/640))
        for color,size in [((0,0,0),4),((255,255,255),1)]:
            cv2.putText(img,label,pos,cv2.FONT_HERSHEY_SIMPLEX,.52*w/640,color,size,cv2.LINE_AA)
    return img


def draw_unverified_guide(frame):
    """Show a possible dashed guide for diagnosis only, never for arming."""
    from overlay import ANALYSIS_WIDTH, find_dashes, trace_center
    height,dashes = find_dashes(frame)
    path = trace_center(dashes,height,[])
    if not path:
        return frame.copy(),False
    h,w = frame.shape[:2]
    pts = np.asarray(path)*[w/ANALYSIS_WIDTH,h/height]
    img = frame.copy()
    cv2.polylines(img,[pts.astype(np.int32)],False,(0,210,255),3,cv2.LINE_AA)
    cv2.putText(img,'GUIDE ONLY - ROAD NOT VERIFIED',(10,30),
                cv2.FONT_HERSHEY_SIMPLEX,.7,(0,210,255),2,cv2.LINE_AA)
    return img,True


class Recording:
    def __init__(self, config, display=None, root='output/races'):
        self.folder = Path(root)/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.folder.mkdir(parents=True)
        (self.folder/'config.json').write_text(json.dumps(config,indent=2))
        self.display = display
        self.queue = Queue(48)
        self.error = None
        self.count = 0
        self.rolling = 'limit' in config and config['limit'] is None
        self.segment_frames = 1500
        self.thread = Thread(target=self.write,daemon=True)
        self.thread.start()

    def __call__(self, frame, cmd, pilot, elapsed, laps, latency, fps, stamp=None, packet=None, age=None):
        if self.error:
            raise RuntimeError(str(self.error))
        try:
            self.queue.put_nowait((frame,cmd,pilot.detector.ground,elapsed,laps,latency,fps,stamp,packet,age,getattr(pilot,'live_fps',fps)))
        except Full:
            raise RuntimeError('Recorder queue full')

    def write(self):
        try:
            while self.write_segment():
                pass
        except Exception as exc:
            self.error = exc

    def write_segment(self):
        videos = []
        folder = self.folder
        start = self.count
        try:
            stream = None
            while True:
                item = self.queue.get()
                if item is None:
                    return False
                if stream is None:
                    if self.rolling:
                        folder = folder / ('slot-%d' % ((start//self.segment_frames)%3))
                        folder.mkdir(exist_ok=True)
                    stream = (folder/'commands.csv').open('w',newline='')
                    out = csv.writer(stream)
                    out.writerow(['time','frame','wheel','speed','capture_monotonic','steering_byte',
                                  'throttle_byte','confidence','estimated_clearance_m','processing_ms',
                                  'decode_to_dispatch_ms','laps','inferred','target_x','target_z'])
                if item is not None:
                    frame,cmd,ground,t,laps,latency,fps,stamp,packet,age,live_fps = item
                    if not videos:
                        for name in ('fpv','overlay'):
                            video = cv2.VideoWriter(str(folder/(name+'.mp4')),
                                cv2.VideoWriter_fourcc(*'mp4v'),fps,frame.shape[1::-1])
                            if not video.isOpened():
                                raise OSError('Video encoder unavailable')
                            videos.append(video)
                    annotated = draw(frame,cmd,ground,t,laps,latency,live_fps)
                    videos[0].write(frame)
                    videos[1].write(annotated)
                    lane = cmd.lane
                    out.writerow([t,self.count-start,cmd.wheel,cmd.speed,stamp,*(packet or (None,None)),
                                  lane.confidence if lane else 0,lane.clearance if lane else None,
                                  latency*1000,age*1000 if age is not None else None,laps,
                                  bool(lane and lane.inferred),*(cmd.target or (None,None))])
                    self.count += 1
                    if self.display:
                        self.display(annotated,cmd,t,laps,latency,live_fps)
                    if self.rolling and self.count-start>=self.segment_frames:
                        return True
        finally:
            if stream is not None:
                stream.close()
            for video in videos:
                video.release()

    def finish(self, result):
        while self.thread.is_alive():
            try:
                self.queue.put(None,timeout=.1)
                break
            except Full:
                continue
        self.thread.join()
        result.update(frames=self.count,recording_error=str(self.error) if self.error else None)
        (self.folder/'summary.json').write_text(json.dumps(result,indent=2))
        if self.error:
            raise RuntimeError(str(self.error))
