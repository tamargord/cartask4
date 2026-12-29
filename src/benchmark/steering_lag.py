"""Estimate command-to-image lag from a recorded v2 run. No motor access.

Run python -m src.benchmark.steering_lag output/real-v2/latest/<run>.
The peak includes actuator dynamics and video delay. Moving backgrounds,
camera handling and long periods of constant steering can bias the result.
"""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np


def estimate(run: Path) -> tuple[int, float, float]:
    with (run / "commands.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    video = cv2.VideoCapture(str(run / "original.mp4"))
    motion = []
    previous = None
    try:
        for _ in rows:
            ok, frame = video.read()
            if not ok:
                break
            # Upper background motion is less affected by road translation.
            gray = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (320, 180))[:90, 50:270]
            if previous is not None:
                points = cv2.goodFeaturesToTrack(previous, 60, 0.01, 6)
                shift = np.nan
                if points is not None:
                    tracked, valid, _ = cv2.calcOpticalFlowPyrLK(previous, gray, points, None)
                    dx = (points - tracked)[valid > 0, 0]
                    if len(dx) > 5:
                        shift = np.median(dx)
                motion.append(shift)
            previous = gray
    finally:
        video.release()

    yaw = np.clip(motion, -15, 15)
    wheel = np.array([float(r["wheel"]) for r in rows])
    times = np.array([float(r["time"]) for r in rows])
    scores = []
    for lag in range(min(26, len(yaw))):
        valid = np.isfinite(yaw[lag:])
        x = wheel[:len(valid)][valid]
        y = yaw[lag:][valid]
        if len(x) >= 100 and x.std() > 5 and y.std() > 0.1:
            seconds = np.median(times[lag:len(yaw)][valid] - times[:len(valid)][valid])
            scores.append((float(np.corrcoef(x, y)[0, 1]), lag, float(seconds)))
    if not scores:
        raise ValueError("Insufficient background motion or steering variation")
    correlation, lag, seconds = max(scores)
    return lag, seconds, correlation


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    for run in parser.parse_args().runs:
        lag, seconds, correlation = estimate(run)
        print(f"{run.name}  {lag} frames  {seconds:.3f}s  correlation={correlation:.3f}")
