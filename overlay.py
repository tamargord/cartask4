"""Detect the dashed track centerline and preview steering and speed from FPV footage."""

import argparse
import csv
import math
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np


ANALYSIS_WIDTH = 424
DEFAULT_CAMERA_URL = "rtsp://172.16.11.1/live/ch00_1"


def find_dashes(frame):
    height = round(frame.shape[0] * ANALYSIS_WIDTH / frame.shape[1])
    small = cv2.resize(frame, (ANALYSIS_WIDTH, height), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    top = round(height * 0.55)
    road = gray[top:]
    local = cv2.GaussianBlur(road, (0, 0), 9)
    mask = ((road < 115) & (cv2.subtract(local, road) > 29)).astype(np.uint8)
    count, labels, boxes, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
    dashes = []
    for label in range(1, count):
        x, y, w, h, area = boxes[label]
        near_camera = y + top + h / 2 > height * 0.79
        max_area, max_height = (1500, 63) if near_camera else (780, 48)
        if not (5 <= area <= max_area and w <= 74 and h <= max_height and area >= 0.31 * w * h):
            continue
        if max(w, h) > 8 * min(w, h) or x == 0 or x + w == road.shape[1]:
            continue
        # A center dash is isolated by light road on both sides.
        margin = max(3, min(8, w))
        left = road[y:y + h, max(0, x - margin - 1):x - 1]
        right = road[y:y + h, x + w + 1:x + w + margin + 1]
        if not left.size or not right.size:
            continue
        inside = road[y:y + h, x:x + w][labels[y:y + h, x:x + w] == label]
        contrast = min(np.median(left), np.median(right)) - np.mean(inside)
        if contrast < 35:
            continue
        center_x, center_y = centers[label]
        dashes.append((float(center_x), float(center_y + top), float(area)))
    return height, dashes


def trace_center(dashes, height, previous):
    """Follow nearby dashes from the car toward the horizon."""
    best_score, best_path = -math.inf, []
    for start in dashes:
        x, y, area = start
        if y < height * 0.68:
            continue
        reference = previous[0][0] if previous else ANALYSIS_WIDTH / 2
        score = 1.5 * (y - 0.8 * height) - 0.23 * abs(x - reference)
        score += 3 * math.log1p(area)
        path = [start]
        while len(path) < 9:
            x, y, area = path[-1]
            heading = (0.0, -1.0)
            if len(path) > 1:
                previous_x, previous_y, _ = path[-2]
                length = math.hypot(x - previous_x, y - previous_y)
                heading = ((x - previous_x) / length, (y - previous_y) / length)
            max_distance = min(90, 24 + 1.15 * (y - 0.55 * height))
            matches = []
            for point in dashes:
                dx, dy = point[0] - x, point[1] - y
                distance = math.hypot(dx, dy)
                if point in path or dy > 5 or not 5 <= distance <= max_distance:
                    continue
                if point[2] > max(9, area * 2.3):
                    continue
                alignment = (heading[0] * dx + heading[1] * dy) / distance
                if alignment < (-0.12 if len(path) == 1 else 0.25):
                    continue
                rank = distance - 22 * alignment
                matches.append((rank, point))
            if not matches:
                break
            rank, point = min(matches)
            path.append(point)
            score += max(2, 16 - 0.14 * rank)
        if len(path) >= 3 and score > best_score:
            best_score, best_path = score, path
    return [point[:2] for point in best_path]


class Controller:
    def __init__(self):
        self.path = []
        self.wheel = 50.0

    def update(self, frame):
        height, dashes = find_dashes(frame)
        self.path = trace_center(dashes, height, self.path)
        if not self.path:
            self.wheel = 50.0
            return [], 50.0, 0.0

        near, ahead = self.path[0], self.path[1]
        for point in self.path[1:]:
            ahead = point
            if math.dist(near, point) >= 37:
                break
        center = ANALYSIS_WIDTH / 2
        offset = (near[0] - center) / center
        lookahead = (ahead[0] - center) / center
        heading = lookahead - offset
        turn = np.clip(0.65 * offset + 0.90 * lookahead + 0.55 * heading, -1.0, 1.0)
        self.wheel += 0.42 * (50 + 50 * turn - self.wheel)
        speed = 58 - 36 * min(1.0, abs(turn) + 0.65 * abs(heading))
        pixels = [
            (round(x * frame.shape[1] / ANALYSIS_WIDTH), round(y * frame.shape[0] / height))
            for x, y in self.path
        ]
        return pixels, float(self.wheel), float(speed)


def annotate(frame, path, wheel, speed):
    if path:
        points = np.asarray(path, dtype=np.int32)
        cv2.polylines(frame, [points], False, (0, 232, 255), 4, cv2.LINE_AA)
        for point in path:
            cv2.circle(frame, point, 4, (0, 232, 255), -1, cv2.LINE_AA)

    scale = max(0.4, frame.shape[1] / 1200)
    status = "Tracking lane" if path else "Lane lost"
    lines = (f"Wheel {wheel:.0f}%   Speed {speed:.0f}%", status)
    for index, line in enumerate(lines):
        origin = 13, round((35 + index * 34) * scale)
        cv2.putText(frame, line, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (20, 20, 20), 5, cv2.LINE_AA)
        color = (245, 245, 245) if path else (110, 180, 255)
        cv2.putText(frame, line, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def process_video(source, destination, preview):
    capture = cv2.VideoCapture(str(source))
    writer = None
    try:
        fps = capture.get(cv2.CAP_PROP_FPS)
        ok, frame = capture.read()
        if not ok or not math.isfinite(fps) or fps <= 0:
            raise ValueError(f"Could not read a video with a valid frame rate from {source}")

        destination.mkdir(parents=True, exist_ok=True)
        overlay_file = destination / f"{source.stem}-overlay.mp4"
        log_file = destination / f"{source.stem}-commands.csv"
        if source.resolve() == overlay_file.resolve():
            raise ValueError("Choose an output directory that will not overwrite the source.")
        writer = cv2.VideoWriter(str(overlay_file), cv2.VideoWriter_fourcc(*"mp4v"), fps, frame.shape[1::-1])
        if not writer.isOpened():
            raise ValueError(f"Could not open the output video {overlay_file}")

        controller = Controller()
        start = perf_counter()
        frame_number = 0
        tracked = 0
        with log_file.open("w", encoding="utf-8", newline="") as file:
            commands = csv.writer(file)
            commands.writerow(("time", "frame", "wheel", "speed"))
            while ok:
                timestamp = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
                if not math.isfinite(timestamp) or timestamp < 0 or (frame_number and timestamp == 0):
                    timestamp = frame_number / fps
                path, wheel, speed = controller.update(frame)
                tracked += bool(path)
                annotate(frame, path, wheel, speed)
                writer.write(frame)
                commands.writerow((f"{timestamp:.6f}", frame_number, f"{wheel:.2f}", f"{speed:.2f}"))
                frame_number += 1
                if preview:
                    cv2.imshow("FPV track preview", frame)
                    delay = max(1, round(1000 * (start + timestamp + 1 / fps - perf_counter())))
                    if cv2.waitKey(delay) & 0xFF in (27, ord("q")):
                        break
                ok, frame = capture.read()

        elapsed = perf_counter() - start
        print(f"{frame_number} frames at {fps:.2f} source fps, {tracked} tracked, {elapsed:.2f} seconds")
        print(f"Overlay: {overlay_file}\nCommands: {log_file}")
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        if preview:
            cv2.destroyAllWindows()


def open_live_camera(url):
    capture = cv2.VideoCapture(
        url,
        cv2.CAP_FFMPEG,
        [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3500],
    )
    if not capture.isOpened():
        capture.release()
        raise ValueError("Could not open the live camera. Check the car's Wi-Fi and camera address.")
    return capture


def preview_live(url, seconds):
    """Preview camera frames and suggested commands without controlling the car."""
    capture = open_live_camera(url)
    window = "Live FPV overlay (preview only)"
    controller = Controller()
    first_frame = None
    frames = 0
    tracked = 0
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                raise ValueError("The live camera stopped sending frames.")
            if first_frame is None:
                first_frame = perf_counter()
                print(f"Live camera connected at {frame.shape[1]} x {frame.shape[0]}. Press Q to close.")
            path, wheel, speed = controller.update(frame)
            annotate(frame, path, wheel, speed)
            frames += 1
            tracked += bool(path)
            cv2.imshow(window, frame)
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                break
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if seconds is not None and perf_counter() - first_frame >= seconds:
                break
        elapsed = perf_counter() - first_frame
        print(f"Previewed {frames} live frames in {elapsed:.2f} seconds. Lane detected in {tracked} frames.")
    finally:
        capture.release()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("video", nargs="?", type=Path, help="Path to a first-person RC video")
    source.add_argument("--live", nargs="?", const=DEFAULT_CAMERA_URL, metavar="URL",
                        help="Preview the live RC camera. Defaults to the course car's RTSP address.")
    parser.add_argument("--seconds", type=float, help="Stop a live preview after this many seconds")
    parser.add_argument("--out", type=Path, default=Path("output"), help="Output folder for a recorded video")
    parser.add_argument("--preview", action="store_true", help="Play a recorded video at its original pace")
    args = parser.parse_args()
    if args.seconds is not None and (
        args.live is None or not math.isfinite(args.seconds) or args.seconds <= 0
    ):
        parser.error("--seconds requires --live and a finite positive duration.")
    try:
        if args.live is not None:
            preview_live(args.live, args.seconds)
        else:
            process_video(args.video, args.out, args.preview)
    except (OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
