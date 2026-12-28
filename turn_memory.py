"""Session-local turn memory. Only completed laps can supply speed hints."""
from collections import deque

import cv2
import numpy as np


class TurnMemory:
    def __init__(self):
        self.samples = deque(maxlen=1800)
        self.views = None
        self.lap = None
        self.last = -1.
        self.matches = 0
        self.hints = 0
        self.index = None

    def complete(self):
        samples = list(self.samples)
        self.samples.clear()
        self.matches = 0
        self.index = None
        self.views = None
        if len(samples)<30:
            return
        # Store non-turns too: a similar straight elsewhere should veto a hint.
        times,views,curves = zip(*samples)
        peaks = np.zeros(len(samples))
        for i,t in enumerate(times):
            ahead = [v for when,v in zip(times[i+1:i+7],curves[i+1:i+7])
                     if .10<=when-t<=.46]
            if len(ahead)>=2:
                peaks[i] = sorted(map(abs,ahead))[-2]
        self.views = np.stack(views)
        self.peaks = peaks

    def observe(self, frame, cmd, t, lap, cfg):
        if lap is None or not cmd.speed or cmd.lane is None:
            self.matches = 0
            return
        if lap != self.lap:
            if self.lap is not None and lap==self.lap+1:
                self.complete()
            self.lap = lap
        if t-self.last<.095:
            return
        self.last = t
        gray = cv2.cvtColor(cv2.resize(frame[frame.shape[0]//2:],(32,14),
                                      interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
        view = gray.astype(np.float32).ravel()
        view -= view.mean()
        view /= max(1.,float(np.linalg.norm(view)))
        self.samples.append((t,view,cmd.curvature))
        if self.views is None or cmd.lane.inferred or cmd.lane.confidence<.7:
            self.matches = 0
            return
        scores = np.einsum('ij,j->i',self.views,view)
        i = int(scores.argmax())
        plausible = self.peaks[scores>max(.90,scores[i]-.025)]
        if not len(plausible) or np.min(plausible)<.85:
            self.matches = 0
            return
        self.matches = self.matches+1 if self.index is not None and 0<=i-self.index<=3 else 1
        self.index = i
        if self.matches>=2 and cmd.speed>cfg.corner:
            cmd.speed = cfg.corner
            cmd.guidance = 'Slow for remembered bend'
            self.hints += 1
