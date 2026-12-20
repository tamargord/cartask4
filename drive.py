"""Follow the drawn lane with the course RC car."""

import argparse
from itertools import combinations
import math
import socket
from threading import Event, Thread
from time import perf_counter, sleep

import cv2
import numpy as np

from overlay import ANALYSIS_WIDTH, DEFAULT_CAMERA_URL, annotate, open_live_camera


CAR_ADDRESS = ("172.16.11.1", 23458)
# Packet layout and neutral values from the course starter's beginner_car_control.py.
NEUTRAL_PACKET = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")
NEUTRAL = 128
FORWARD_OFFSET = 18
MAX_FRAME_AGE = 0.25
LANE_RECOVERY_TIME = 0.25
COMMAND_PERIOD = 0.05
WINDOW = "RC drive - Q or Esc to stop"


def send_command(sock, steering=NEUTRAL, throttle=NEUTRAL):
    packet = bytearray(NEUTRAL_PACKET)
    packet[9] = steering
    packet[10] = throttle
    packet[14] = packet[9] ^ packet[10] ^ packet[11]
    sock.sendto(packet, CAR_ADDRESS)


def corner_dashes(dashes, edges, height):
    """Confirm a sharp turn from regularly spaced ink between two boundaries."""
    for start in sorted(dashes, key=lambda p: -p[1]):
        if start[1] < height * .93 or abs(start[0] / ANALYSIS_WIDTH - .5) > .25:
            continue
        for sign in (-1, 1):
            chain = [start]
            while len(chain) < 6:
                x, y = chain[-1]
                choices = [(u, v) for u, v in dashes
                           if 18 <= sign * (u - x) <= 45 and 1 < y - v <= 18
                           and v > .80 * height]
                if not choices:
                    break
                chain.append(min(choices, key=lambda p: math.dist(p, (x, y))))
            if len(chain) < 5 or start[1] - chain[-1][1] < .09 * height:
                continue
            for a, b in combinations(edges, 2):
                rows = sorted(a.keys() & b.keys())
                if len(rows) < 3:
                    continue
                hits = 0
                for x, y in chain:
                    if not rows[0] <= y <= rows[-1] + 6:
                        continue
                    lo, hi = sorted(np.interp(y, rows, [edge[r] for r in rows]) for edge in (a, b))
                    if .50 * ANALYSIS_WIDTH < hi - lo < .82 * ANALYSIS_WIDTH and abs(x - (lo + hi)/2) < .18 * (hi - lo):
                        hits += 1
                if hits >= 4:
                    return chain
    return []


def find_drawn_lane(frame, previous=()):
    """Acquire the lane using a dash, then track both ink edges through dash gaps."""
    height = round(frame.shape[0] * ANALYSIS_WIDTH / frame.shape[1])
    small = cv2.resize(frame, (ANALYSIS_WIDTH, height), interpolation=cv2.INTER_AREA)
    top = round(0.70 * height)
    road = small[top:]
    gray = cv2.cvtColor(road, cv2.COLOR_BGR2GRAY)
    mask = ((road[:, :, 2] < 85) & (gray < 75)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, labels, boxes, centers = cv2.connectedComponentsWithStats(mask)
    dashes = []
    edges = []
    rows = [round(fraction * height) for fraction in
            (0.99, 0.96, 0.93, 0.90, 0.87, 0.84, 0.81, 0.78, 0.75, 0.72)]
    for label, (x, y, width, thickness, area) in enumerate(boxes[1:], 1):
        cx, cy = centers[label]
        if thickness >= 0.08 * height and area >= 65:
            samples = {}
            for row in rows:
                points = np.flatnonzero(labels[row - top] == label)
                if (
                    1 <= len(points) <= 24
                    and points[-1] - points[0] <= 24
                    and 0.04 * ANALYSIS_WIDTH <= points[0]
                    and points[-1] <= 0.96 * ANALYSIS_WIDTH
                ):
                    samples[row] = points.mean()
            if len(samples) >= 3:
                edges.append(samples)
        if x == 0 or x + width == ANALYSIS_WIDTH or y == 0:
            continue
        if 8 <= area <= 300 and 3 <= width <= 48 and 2 <= thickness <= 48:
            dashes.append((cx, cy + top))

    best_path, best_score = [], math.inf
    for first, second in combinations(edges, 2):
        shared = sorted(first.keys() & second.keys(), reverse=True)
        # Near the apex, perspective can widen the closest rows beyond the
        # lane model. Keep the supported part of the same two boundaries.
        while shared and abs(first[shared[0]] - second[shared[0]]) > 0.60 * ANALYSIS_WIDTH:
            shared.pop(0)
        while shared and abs(first[shared[-1]] - second[shared[-1]]) > 0.68 * ANALYSIS_WIDTH:
            shared.pop()
        if len(shared) < 3 or shared[0] - shared[-1] < 0.08 * height:
            continue
        a, b = (np.asarray([edge[row] for row in shared]) for edge in (first, second))
        widths = np.abs(b - a)
        if min(widths) < 22 or max(widths) > 0.68 * ANALYSIS_WIDTH:
            continue
        if np.any((a < b) != (a[0] < b[0])):
            continue
        middle = (a + b) / 2
        dash_error = math.inf
        matched_rows = []
        for x, y in dashes:
            if not shared[-1] - 0.06 * height <= y <= shared[0] + 8:
                continue
            center = np.interp(y, shared[::-1], middle[::-1])
            width = np.interp(y, shared[::-1], widths[::-1])
            error = abs(x - center) / width
            if error <= 0.15 and shared[-1] <= y <= shared[0] + 4:
                matched_rows.append(y)
            dash_error = min(dash_error, error)
        if max(widths) > 0.60 * ANALYSIS_WIDTH and (
            len(matched_rows) < 2 or max(matched_rows) - min(matched_rows) < 8
        ):
            continue
        # A bend can make the lane look wider higher in the image. Require a
        # visible dash before accepting that geometry.
        if widths[-1] >= widths[0] and dash_error > 0.20:
            continue
        score = dash_error
        if previous:
            prev_x, prev_y = np.asarray(previous).T
            sample_rows = np.asarray(shared)
            common = (prev_y[-1] <= sample_rows) & (sample_rows <= prev_y[0])
            if np.count_nonzero(common) >= 2:
                expected = np.interp(sample_rows[common], prev_y[::-1], prev_x[::-1])
                drift = abs(middle[common] - expected) / widths[common]
                if max(drift) <= 0.22:
                    score = min(score, 0.06 + float(np.mean(drift)))
        if score <= 0.20 and score < best_score:
            best_score = score
            best_path = list(zip(middle.tolist(), shared))
    # A tight corner can carry one boundary out of view. Extend only an
    # established lane with a continuous chain of painted center dashes.
    if best_path and best_path[-1][1] > 0.80 * height:
        extension = []
        x, y = best_path[-1]
        direction = np.sign(x - best_path[0][0])
        while direction and len(extension) < 4:
            candidates = [(u, v) for u, v in dashes
                          if 0.78 * height < v < y - 1 and y - v < 17
                          and max(3, y - v) < direction * (u - x) < 37]
            if not candidates:
                break
            x, y = min(candidates, key=lambda p: math.dist(p, (x, y)))
            extension.append((x, y))
        if len(extension) >= 3:
            best_path.extend(extension)
    return height, best_path or corner_dashes(dashes, edges, height)


def road_steering(path, frame_width):
    """Steer into the direction of the road before the car reaches the bend."""
    near, far = path[0], path[-1]
    target = path[round(0.65 * (len(path) - 1))]
    offset = (target[0] - frame_width / 2) / (frame_width / 2)
    heading = math.atan2(far[0] - near[0], near[1] - far[1])
    # Compensate for right drift on the practice car. Use the heading only
    # when the far end continues well past center into the same turn.
    turn = 3 * offset - 0.15
    if abs(far[0] / frame_width - 0.5) > 0.12 and heading * offset > 0:
        turn = 0.90 * heading + 0.75 * (2 * near[0] / frame_width - 1)
    return 50 + 50 * max(-1, min(1, turn))


class LiveFrames(Thread):
    """Keep reading while the drive loop checks for a stalled stream."""

    def __init__(self):
        super().__init__(daemon=True)
        self.stop = Event()
        self.latest = None
        self.error = None

    def run(self):
        try:
            capture = open_live_camera(DEFAULT_CAMERA_URL)
            try:
                while not self.stop.is_set():
                    ok, frame = capture.read()
                    if not ok:
                        raise ValueError("The live camera stopped sending frames.")
                    self.latest = perf_counter(), frame
            finally:
                capture.release()
        except (ValueError, cv2.error) as error:
            self.error = error


def follow_lane(sock, frames, seconds, preview, *, observe=None, cancelled=None):
    startup_deadline = perf_counter() + 8
    aligned_since = None
    drive_deadline = None
    previous_frame = None
    next_command = 0
    sent = 0
    steering_wheel = 50.0
    lane = []
    lane_lost_at = None
    while True:
        now = perf_counter()
        if cancelled and cancelled():
            return "Stop requested."
        if drive_deadline is not None and now >= drive_deadline:
            return f"Time limit reached. Sent {sent} forward commands."
        if frames.error is not None:
            raise ValueError(str(frames.error))
        latest = frames.latest
        if latest is not previous_frame and latest is not None:
            previous_frame = latest
            timestamp, frame = latest
            height, detected = find_drawn_lane(frame, lane)
            if detected or drive_deadline is None:
                lane = detected
            path = [(round(x * frame.shape[1] / ANALYSIS_WIDTH), round(y * frame.shape[0] / height))
                    for x, y in detected]
            if path:
                target_wheel = road_steering(path, frame.shape[1])
                steering_wheel += 0.55 * (target_wheel - steering_wheel)
                speed = 58 - 36 * abs(steering_wheel - 50) / 50
            else:
                steering_wheel = 50.0
                speed = 0.0
            if preview:
                display = frame.copy()
                annotate(display, path, steering_wheel, speed)
                cv2.imshow(WINDOW, display)

        if preview and previous_frame is not None and (
            cv2.waitKey(1) & 0xFF in (27, ord("q"))
            or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1
        ):
            return "Stopped by user."

        now = perf_counter()
        fresh = previous_frame is not None and now - timestamp <= MAX_FRAME_AGE
        lane_visible = (
            fresh and path
            and 0.15 <= path[0][0] / frame.shape[1] <= 0.85
            and path[0][1] >= 0.76 * frame.shape[0]
        )
        if drive_deadline is None:
            if now >= startup_deadline:
                return "No drive commands sent. The camera did not see a centered lane."
            aligned = (
                lane_visible
                and abs(path[0][0] / frame.shape[1] - 0.5) <= 0.15
                and path[0][1] - path[-1][1] >= 0.07 * frame.shape[0]
            )
            if aligned:
                if aligned_since is None:
                    aligned_since = now
                if now - aligned_since >= 0.5:
                    drive_deadline = now + seconds
            else:
                aligned_since = None
        elif not fresh:
            return f"Video stalled. Sent {sent} forward commands before stopping."
        elif not lane_visible:
            if lane_lost_at is None:
                send_command(sock)
                lane_lost_at = now
                next_command = now + COMMAND_PERIOD
            if now - lane_lost_at >= LANE_RECOVERY_TIME:
                return f"Lane lost. Sent {sent} forward commands before stopping."
        else:
            lane_lost_at = None

        if observe and previous_frame is not None:
            elapsed = 0 if drive_deadline is None else seconds - (drive_deadline - now)
            observe(timestamp, frame, path, steering_wheel, speed if drive_deadline and lane_visible else 0,
                    elapsed, "Aligning" if drive_deadline is None else "Racing" if lane_visible else "Lane lost")

        if drive_deadline is not None and now >= next_command:
            now = perf_counter()
            if cancelled and cancelled():
                return "Stop requested."
            if now - timestamp > MAX_FRAME_AGE:
                return "Video stalled."
            if now >= drive_deadline:
                continue
            if lane_visible:
                steering = NEUTRAL + round((steering_wheel - 50) * 64 / 50)
                throttle = NEUTRAL + FORWARD_OFFSET - round((58 - speed) / 36)
                send_command(sock, steering, throttle)
                sent += 1
            else:
                send_command(sock)
            next_command = now + COMMAND_PERIOD
        sleep(0.005)


def drive(seconds, preview):
    frames = LiveFrames()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(COMMAND_PERIOD)
        frames.start()
        try:
            result = follow_lane(sock, frames, seconds, preview)
        finally:
            frames.stop.set()
            try:
                for _ in range(10):
                    send_command(sock)
                    sleep(COMMAND_PERIOD)
            finally:
                if preview:
                    cv2.destroyAllWindows()
                frames.join()
        print(result, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, required=True, help="Maximum time to drive")
    parser.add_argument("--preview", action="store_true", help="Show live video and enable Q/Esc to stop")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        parser.error("--seconds must be greater than zero and at most 60.")
    try:
        drive(args.seconds, args.preview)
    except (OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "Stopped by user.\n")


if __name__ == "__main__":
    main()
