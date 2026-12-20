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


def find_drawn_lane(frame, previous=()):
    """Follow the midpoint of two continuous black boundaries enclosing the car."""
    height = round(frame.shape[0] * ANALYSIS_WIDTH / frame.shape[1])
    small = cv2.resize(frame, (ANALYSIS_WIDTH, height), interpolation=cv2.INTER_AREA)
    top = round(0.70 * height)
    road = small[top:]
    gray = cv2.cvtColor(road, cv2.COLOR_BGR2GRAY)
    mask = ((road[:, :, 2] < 85) & (gray < 75)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, labels, boxes, _ = cv2.connectedComponentsWithStats(mask)
    edges = []
    rows = [round(fraction * height) for fraction in
            (0.99, 0.96, 0.93, 0.90, 0.87, 0.84, 0.81, 0.78, 0.75, 0.72)]
    for label, (x, y, width, thickness, area) in enumerate(boxes[1:], 1):
        if thickness >= 0.08 * height and area >= 65:
            samples = {}
            for row in rows:
                points = np.flatnonzero(labels[row - top] == label)
                # A border shadow can touch the painted line elsewhere in
                # this component. Keep only a single unambiguous interior run.
                if len(points) and points[-1] - points[0] + 1 != len(points):
                    runs = np.split(points, np.flatnonzero(np.diff(points) > 1) + 1)
                    interior = [run for run in runs if run[0] >= .04 * ANALYSIS_WIDTH
                                and run[-1] <= .96 * ANALYSIS_WIDTH]
                    if len(interior) != 1:
                        continue
                    points = interior[0]
                if (
                    1 <= len(points) <= 48
                    and points[-1] - points[0] <= 48
                    and len(points) >= .70 * (points[-1] - points[0] + 1)
                    and 0.04 * ANALYSIS_WIDTH <= points[0]
                    and points[-1] <= 0.96 * ANALYSIS_WIDTH
                ):
                    samples[row] = points.mean()
            if len(samples) >= 3:
                edges.append(samples)

    candidates = []
    for first, second in combinations(edges, 2):
        shared = sorted(first.keys() & second.keys(), reverse=True)
        if not shared or shared[0] < .90 * height:
            continue
        if first[shared[0]] > second[shared[0]]:
            first, second = second, first
        # Both lines must surround the car in the foreground. Never use
        # two stripes from an adjacent lane or steer from just one edge.
        if not first[shared[0]] < .47 * ANALYSIS_WIDTH < .53 * ANALYSIS_WIDTH < second[shared[0]]:
            continue
        path = []
        for y in shared:
            left, right = first[y], second[y]
            width = right - left
            if not .09 * ANALYSIS_WIDTH <= width <= .82 * ANALYSIS_WIDTH:
                break
            if path:
                last = path[-1][1]
                dy = last - y
                # A receding outside boundary sweeps across the frame on
                # a hairpin. Accept this only when both edges turn together.
                dl, dr = left - first[last], right - second[last]
                bend = dl * dr > 0 and min(abs(dl), abs(dr)) >= .5 * dy
                if (dy > .065 * height or max(abs(dl), abs(dr)) > (9 if bend else 5) * dy
                        or abs(width - (second[last] - first[last])) > (8 if bend else 4) * dy):
                    break
            path.append((float(left + right) / 2, y))
        if len(path) < 4 or path[0][1] - path[-1][1] < .08 * height:
            continue
        if previous:
            px, py = np.asarray(previous).T
            errors = [abs(x - np.interp(y, py[::-1], px[::-1])) / (second[y] - first[y])
                      for x, y in path if py[-1] <= y <= py[0]]
            if len(errors) < 2 or max(errors) > .25:
                continue
        candidates.append(path)
    # Ambiguous markings should stop the car rather than select a road at random.
    return height, candidates[0] if len(candidates) == 1 else []


def road_steering(path, frame_width):
    """Steer into the direction of the road before the car reaches the bend."""
    near, far = path[0], path[-1]
    target = path[round(0.65 * (len(path) - 1))]
    offset = (target[0] - frame_width / 2) / (frame_width / 2)
    heading = math.atan2(far[0] - near[0], near[1] - far[1])
    # Compensate for right drift on the practice car. Use the heading only
    # when the far end continues well past center into the same turn.
    turn = 3 * offset - 0.15
    far_offset = far[0] / frame_width - 0.5
    if ((abs(heading) > 1.1 and far_offset * heading > 0.04)
            or (abs(far_offset) > 0.12 and heading * offset > 0)):
        turn = 0.90 * heading + 0.75 * (2 * near[0] / frame_width - 1)
    elif len(path) >= 6 and abs(near[0] / frame_width - .5) <= .07:
        # Begin turning while the near road is still centered. Require the
        # last two segments to agree so one noisy point cannot start a turn.
        a, b, c = path[-3:]
        if ((b[0] - a[0]) * heading > 0 and (c[0] - b[0]) * heading > 0
                and far_offset * heading > 0):
            weight = min(1.0, max(0.0, (abs(far_offset) - .025) / .095))
            anticipated = .90 * heading + .75 * (2 * near[0] / frame_width - 1)
            turn += weight * (anticipated - turn)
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
