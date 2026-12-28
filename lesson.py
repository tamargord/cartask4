"""One manual demonstration. Never sends commands or enables driving."""
import csv
from datetime import datetime
import json
from pathlib import Path
from queue import Queue, Full
from threading import Thread
from time import perf_counter
import cv2
import numpy as np


def features(frame):
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    crop = gray[int(.60*len(gray)):]
    lines = cv2.subtract(cv2.GaussianBlur(crop,(0,0),7),crop)
    return cv2.resize(lines,(16,6),interpolation=cv2.INTER_AREA).flatten().astype(float)/32


def fit(folder):
    with (folder/'commands.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    video = cv2.VideoCapture(str(folder/'camera.avi'))
    x,y = [],[]
    try:
        for row in rows:
            ok,frame = video.read()
            if not ok:
                raise ValueError('Video incomplete')
            if int(row['throttle'])>128:
                x.append(features(frame))
                y.append((int(row['steering'])-128)/64)
    finally:
        video.release()
    summary = dict(frames=len(rows),forward=len(y),left=y.count(-1),right=y.count(1))
    if len(y)>=40 and len(set(y))>=2:
        x,y = np.array(x),np.array(y)
        def train(a,b):
            mu = a.mean(0)
            z = a-mu
            return mu,np.linalg.solve(z.T@z+2*np.eye(z.shape[1]),z.T@(b-b.mean())),b.mean()
        cut = int(.75*len(y))
        mu,w,b = train(x[:cut],y[:cut])
        pred = np.clip((x[cut:]-mu)@w+b,-1,1)
        summary.update(test_mae=float(np.mean(abs(pred-y[cut:]))),
                       straight_mae=float(np.mean(abs(y[cut:]))))
        mu,w,b = train(x,y)
        np.savez(folder/'steering.npz',mean=mu,weights=w,bias=b)
    (folder/'summary.json').write_text(json.dumps(summary,indent=2))
    return 'Model saved for review' if 'test_mae' in summary else 'Saved. Need more forward driving and turns'


class Lesson:
    def __init__(self, continuous=False):
        self.continuous = continuous
        self.folder = Path('output')/datetime.now().strftime('lesson-%Y%m%d-%H%M%S-%f')
        self.folder.mkdir(parents=True)
        self.q = Queue(32)
        self.status = 'Preparing recorder'
        self.active = True
        Thread(target=self.run,daemon=True).start()

    def sample(self,latest,command,armed):
        if self.active:
            try:
                self.q.put_nowait((perf_counter(),latest,command,armed))
            except Full:
                pass

    def run(self):
        try:
            self.record()
        except Exception as e:
            self.status = 'Recorder error: '+str(e)
        finally:
            self.active = False

    def record(self):
        path = self.folder
        video = cv2.VideoWriter(str(path/'camera.avi'),cv2.VideoWriter_fourcc(*'MJPG'),20,(640,360))
        if not video.isOpened():
            raise OSError('Cannot open video')
        start = last = None
        count = 0
        try:
            with (path/'commands.csv').open('w',newline='',buffering=1) as stream:
                log = csv.writer(stream)
                log.writerow(['frame','seconds','steering','throttle','camera_age_s'])
                self.status = 'Waiting for camera' if self.continuous else 'Ready to record on Enable driving'
                while True:
                    now,latest,command,armed = self.q.get()
                    if self.continuous and (path/'STOP').exists():
                        break
                    if start is None:
                        if (not self.continuous and not armed) or latest is None:
                            continue
                        start = now
                    if not self.continuous and (not armed or now-start>=180):
                        break
                    if latest is None or latest[0]==last:
                        continue
                    last,frame = latest
                    video.write(cv2.resize(frame,(640,360),interpolation=cv2.INTER_AREA))
                    log.writerow([count,round(now-start,4),*command,round(now-last,4)])
                    count += 1
                    self.status = f'REC {count} frames | ' + ('Space stops car only' if self.continuous else 'Space to finish')
        finally:
            video.release()
        self.active = False
        self.status = 'Learning from recording'
        self.status = fit(path)
