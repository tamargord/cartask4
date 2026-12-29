"""Learn bounded steering corrections from repeated views of the RC track."""
from pathlib import Path
import numpy as np
from learn_road import dashes, feature
from road_assist import RoadAssist


class TrackMemory(RoadAssist):
    def __init__(self, folder, runs):
        super().__init__(folder)
        self.samples = []
        self.runs = Path(runs)
        examples = []
        for run in sorted(Path(runs).glob("run[0-9]*.npz"))[-50:]:
            with np.load(run) as recording:
                frames, data = recording["images"], recording["data"]
            pairs = [dashes(f) for f in frames]
            for i, (t, wheel, speed, elapsed) in enumerate(data):
                j = np.searchsorted(data[:, 0], t + .65)
                if j >= len(data):
                    break
                if (elapsed < .25 or data[j, 0]-t > .78 or
                        np.min(data[i:j+1, 2]) <= 0 or pairs[i] is None or pairs[j] is None):
                    continue
                error = pairs[j][1] - 160
                if abs(error) < 10 or abs(error) > 85:
                    continue
                examples.append((feature(frames[i]), pairs[i], np.clip(.35*error, -14, 14)))
        self.examples = len(examples)
        if examples:
            self.views, self.positions, self.adjustments = map(np.asarray, zip(*examples))
        self.used = 0

    def predict(self, frame, path, wheel):
        base = super().predict(frame, path, wheel)
        if self.examples < 5:
            return base
        pair = dashes(frame)
        if pair is None:
            return base
        scores = self.views @ feature(frame)
        scores[np.max(abs(self.positions-pair), axis=1) > 12] = 0
        ids = np.argpartition(scores, -5)[-5:]
        values = self.adjustments[ids]
        delta = np.median(values)
        if (scores[ids].min() < .65 or np.any(values*delta <= 0)
                or delta*(pair[1]-160) < -60 or delta*(base-50) < 0):
            return base
        if 0 < base < 100:
            self.used += 1
        return float(np.clip(base+delta, 0, 100))

    def record(self, timestamp, frame, path, wheel, speed, elapsed, state):
        import cv2
        if not self.samples or timestamp > self.samples[-1][0][0]:
            self.samples.append(((timestamp, wheel, speed, elapsed), cv2.resize(frame, (320, 180))))

    def save(self):
        from time import time_ns
        if any(row[2] > 0 for row, _ in self.samples):
            data, images = zip(*self.samples)
            self.runs.mkdir(exist_ok=True, parents=True)
            np.savez_compressed(self.runs / f"run{time_ns()}.npz", data=data, images=images)
        print(f"{self.examples} examples, {self.used} matching frames")


