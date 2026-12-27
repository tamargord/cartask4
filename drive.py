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
from pursuit import pursuit_steering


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
    height, path, _ = _lane_with_corner(frame, previous)
    return height, path


def _lane_with_corner(frame, previous):
    height = round(frame.shape[0] * ANALYSIS_WIDTH / frame.shape[1])
    small = cv2.resize(frame, (ANALYSIS_WIDTH, height), interpolation=cv2.INTER_AREA)
    top = round(0.70 * height)
    road = small[top:]
    gray = cv2.cvtColor(road, cv2.COLOR_BGR2GRAY)
    mask = ((road[:, :, 2] < 85) & (gray < 75)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, labels, boxes, _ = cv2.connectedComponentsWithStats(mask)
    edges = []
    spans = {}
    rows = [round(fraction * height) for fraction in
            (0.99, 0.96, 0.93, 0.91, 0.90, 0.87, 0.84, 0.81, 0.78, 0.75, 0.72)]
    for label, (x, y, width, thickness, area) in enumerate(boxes[1:], 1):
        if thickness >= 0.08 * height and area >= 65:
            samples = {}
            for row in rows:
                # A solid edge can reach the bottom corner before the bend.
                margin = (.01 if row >= round(.90 * height) else .04) * ANALYSIS_WIDTH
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
                    and margin <= points[0]
                    and points[-1] <= ANALYSIS_WIDTH - margin
                ):
                    samples[row] = points.mean()
            if len(samples) >= 3 and any(.04 * ANALYSIS_WIDTH <= x <= .96 * ANALYSIS_WIDTH
                                         for x in samples.values()):
                edges.append(samples)
                spans[id(samples)] = (x, x + width)

    candidates = []
    for first, second in combinations(edges, 2):
        shared = sorted(first.keys() & second.keys(), reverse=True)
        if not shared or shared[0] < round(.90 * height):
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
                if (dy > .065 * height or max(abs(dl), abs(dr)) > (11 if bend else 5) * dy
                        or abs(width - (second[last] - first[last])) > (10 if bend else 4) * dy):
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
        # Reject pairs spanning another continuous foreground boundary.
        if any(sum(first[y] < edge[y] < second[y] for _, y in path[:5]
                   if y in edge) >= 4 for edge in edges):
            continue
        # Look along the inside paint where it turns horizontal and
        # can no longer be sampled by the paired row scan.
        y = path[-1][1]
        reach_left = first[y] - spans[id(first)][0]
        reach_right = spans[id(second)][1] - second[y]
        corner = None
        # A close corner leaves only four paired rows below the bend.
        if len(path) >= 4 and y <= round(.90 * height):
            if reach_left > .18 * ANALYSIS_WIDTH and path[-1][0] < path[0][0] - 6:
                corner = 0.0
            elif reach_right > .18 * ANALYSIS_WIDTH and path[-1][0] > path[0][0] + 6:
                corner = 100.0
        candidates.append((path, corner))
    # Ambiguous markings should stop the car rather than select a road at random.
    path, corner = candidates[0] if len(candidates) == 1 else ([], None)
    return height, path, corner


def clipped_lane(frame):
    """Track a bend where one solid edge exits through the side of the image."""
    gray = cv2.cvtColor(cv2.resize(frame, (640, 360)), cv2.COLOR_BGR2GRAY)
    for mirrored, view in enumerate((gray, gray[:, ::-1])):
        path, marks, edges = [], [], []
        for y in range(354, 263, -6):
            pixels = np.flatnonzero(view[y] < 85)
            runs = [r.mean() for r in np.split(pixels, np.flatnonzero(np.diff(pixels)>1)+1)
                    if 2 <= len(r) <= 16 and r[-1] < 600]
            if not runs:
                break
            outer = runs.pop()
            if not path:
                if not 363 < outer < 480:
                    break
            elif not 1 <= last - outer <= 19:
                break
            last = outer
            if runs and runs[0] < 55:
                edges.append((y, runs.pop(0)))
            if runs:
                if len(runs) != 1 or not 65 < outer-runs[0] < 210:
                    break
                marks.append((y, runs[0]))
            path.append(y)
        if len(path) < 14 or len(edges) < 4 or len(marks) < 5:
            continue
        ys, xs = np.array(edges).T
        if max(np.diff(ys)*-1) > 12 or not 3 <= xs[-1]-xs[0] <= 35:
            continue
        ys, xs = np.array(marks).T
        if ys[0] < 342 or ys[-1] > 288 or not 145 < xs[0] < 260:
            continue
        guide = np.polyfit(ys, xs, 2)
        if max(abs(np.polyval(guide, ys)-xs)) > 9 or xs[-1] >= xs[0]:
            continue
        return [(round((639-x if mirrored else x)*frame.shape[1]/640),
                 round(y*frame.shape[0]/360)) for y in path
                if ys[-1] <= y <= ys[0] for x in [np.polyval(guide, y)]]
    return []


def road_steering(path, frame_width):
    """Steer into the direction of the road before the car reaches the bend."""
    near, far = path[0], path[-1]
    target = path[round(0.65 * (len(path) - 1))]
    offset = (target[0] - frame_width / 2) / (frame_width / 2)
    heading = math.atan2(far[0] - near[0], near[1] - far[1])
    # On a hairpin the visible path can end near image center even
    # though the entire lane is already heading sharply sideways.
    if (abs(heading) > .72 and abs(near[0] / frame_width - .5) < .09 and
            all((b[0] - a[0]) * heading > 0 for a, b in zip(path, path[1:]))):
        return 0.0 if heading < 0 else 100.0
    # Compensate for right drift on the practice car. Use the heading only
    # when the far end continues well past center into the same turn.
    turn = 3 * offset - 0.15
    far_offset = far[0] / frame_width - 0.5
    # On a straight, the fixed trim can overpower small right corrections.
    # Use the foreground midpoint and ease off as the car turns back in.
    near_error = near[0] / frame_width - .5
    if len(path) >= 5 and max(abs(x - near[0]) for x, _ in path[:-1]) <= .045 * frame_width:
        ahead_error = target[0] / frame_width - .5
        trim = .15 * max(0., 1 - abs(near_error) / .05)
        turn = 7 * near_error + 4 * (ahead_error - near_error) - trim
        return 50 + 50 * max(-1, min(1, turn))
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
        self.archive = None
        self.error = None

    def run(self):
        try:
            capture = open_live_camera(DEFAULT_CAMERA_URL)
            fps = capture.get(cv2.CAP_PROP_FPS)
            self.fps = fps if 1 <= fps <= 120 else 25.
            try:
                while not self.stop.is_set():
                    ok, frame = capture.read()
                    if not ok:
                        raise ValueError("The live camera stopped sending frames.")
                    sample = perf_counter(), frame
                    archive = self.archive
                    if archive is not None:
                        archive.append(sample)
                    self.latest = sample
            finally:
                capture.release()
        except (ValueError, cv2.error) as error:
            self.error = error


def follow_lane(sock, frames, seconds, preview, *, observe=None, cancelled=None, assist=None,
                allow_recenter=False, pursuit=False):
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
            height, detected, corner = _lane_with_corner(frame, lane)
            if detected or drive_deadline is None:
                lane = detected
            path = [(round(x * frame.shape[1] / ANALYSIS_WIDTH), round(y * frame.shape[0] / height))
                    for x, y in detected]
            if not path and hasattr(assist, "recover"):
                path = assist.recover(frame)
            if not path and allow_recenter:
                path = clipped_lane(frame)
            if path:
                target_wheel = corner if corner is not None else road_steering(path, frame.shape[1])
                if pursuit and corner is None:
                    command = pursuit_steering(path, frame.shape[1], frame.shape[0])
                    # A short lookahead can still point into the previous
                    # turn on an S-bend. Preserve a clear reversal cue.
                    if command is not None and (command-50)*(target_wheel-50) >= -225:
                        target_wheel = command
                if corner is not None and hasattr(assist, "check_corner"):
                    target_wheel = assist.check_corner(frame, path, corner)
                if assist is not None and corner is None:
                    target_wheel = assist.predict(frame, path, target_wheel)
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
                and (abs(path[0][0] / frame.shape[1] - 0.5) <= 0.15 or (
                    allow_recenter and len(path) >= 5 and (path[0][1] >= .90 * frame.shape[0]
                        or (not detected and len(path)>=7 and path[0][1]>=.88*frame.shape[0]))
                    and abs(path[0][0] / frame.shape[1] - .5) <= .22
                    and (path[0][0] - frame.shape[1] / 2) * (steering_wheel - 50) > 0
                ))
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


def drive(seconds, preview, learn=None, pursuit=False):
    assist = None
    if learn:
        from track_memory import TrackMemory
        assist = TrackMemory(learn, 'output')
    frames = LiveFrames()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(COMMAND_PERIOD)
        frames.start()
        try:
            result = follow_lane(sock, frames, seconds, preview, allow_recenter=True,
                                 pursuit=pursuit,
                                 assist=assist, observe=assist.record if assist else None)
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
                if assist:
                    assist.save()
        print(result, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, required=True, help="Maximum time to drive")
    parser.add_argument("--preview", action="store_true", help="Show live video and enable Q/Esc to stop")
    parser.add_argument("--learn", metavar="LESSON", help="Use a road_geometry.npz lesson folder and learn from local runs")
    parser.add_argument("--pursuit", action="store_true", help="Use adaptive pure pursuit on OpenCV lane midpoints")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        parser.error("--seconds must be greater than zero and at most 60.")
    try:
        drive(args.seconds, args.preview, args.learn, args.pursuit)
    except (OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "Stopped by user.\n")


if __name__ == "__main__":
    main()
