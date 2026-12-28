"""Run a one-minute autonomous FPV race on a simulated practice track."""

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from overlay import Controller, annotate


WIDTH, HEIGHT = 640, 360
FPS = 25
RACE_SECONDS = 60
CAR_LENGTH, CAR_WIDTH = 0.20, 0.11
CAR_RADIUS = math.hypot(CAR_LENGTH, CAR_WIDTH) / 2
TRACKS = {"practice": (4.0, 1.0), "compact": (2.8, 0.75), "hairpin": (1.5, 0.5)}
LANE_WIDTH = 0.66
SUBSTEPS = 4


@dataclass(frozen=True)
class Track:
    straight: float
    radius: float

    @property
    def length(self):
        return 2 * self.straight + math.tau * self.radius

    def coordinates(self, x, y):
        """Return arc position and signed centerline offset for world coordinates."""
        tangent_x = np.clip(x, 0, self.straight)
        offset = np.hypot(x - tangent_x, y) - self.radius
        right_arc = self.straight + self.radius * (np.arctan2(y, x - self.straight) + math.pi / 2)
        left_arc = 2 * self.straight + self.radius * (
            math.pi / 2 + (np.arctan2(y, x) % math.tau)
        )
        along = np.where(y < 0, x, 2 * self.straight + math.pi * self.radius - x)
        along = np.where(x < 0, left_arc, np.where(x > self.straight, right_arc, along))
        return along % self.length, offset

    def clearance(self, x, y):
        # The bounding circle makes this a conservative whole-car lane check.
        nearest_x = min(self.straight, max(0.0, x))
        offset = abs(math.hypot(x - nearest_x, y) - self.radius)
        return LANE_WIDTH / 2 - offset - CAR_RADIUS


@dataclass
class Car:
    x: float
    y: float
    heading: float
    speed: float = 0.0
    steering: float = 0.0

    def step(self, wheel, speed, dt):
        # Speed and steering commands drive targets with bounded actuator rates.
        target_speed = 1.8 * speed / 100
        target_angle = math.radians(28) * (50 - wheel) / 50
        self.speed += max(-3.5 * dt, min(2.3 * dt, target_speed - self.speed))
        self.steering += max(-5.0 * dt, min(5.0 * dt, target_angle - self.steering))
        yaw_change = self.speed * math.tan(self.steering) / 0.15 * dt
        mid_heading = self.heading + yaw_change / 2
        self.x += self.speed * math.cos(mid_heading) * dt
        self.y += self.speed * math.sin(mid_heading) * dt
        self.heading = (self.heading + yaw_change) % math.tau


class Camera:
    """Render a low forward-facing pinhole camera over the practice surface."""

    pixels_per_meter = 180
    margin = 3.5

    def __init__(self, track, focal=405.0):
        if hasattr(track, "surface"):
            self.texture = track.surface(self.pixels_per_meter, self.margin)
        else:
            self._oval(track)

        rows, cols = np.indices((HEIGHT, WIDTH), dtype=np.float32)
        pitch = math.radians(3.0)
        lateral = (cols - (WIDTH - 1) / 2) / focal
        down = (rows - (HEIGHT - 1) / 2) / focal
        ray_down = math.sin(pitch) + down * math.cos(pitch)
        distance = 0.115 / np.maximum(ray_down, 0.01)
        self.ground = ray_down > 0.01
        self.forward = distance * (math.cos(pitch) - down * math.sin(pitch))
        self.right = distance * lateral
        self.pan = np.arctan2(lateral, math.cos(pitch) - down * math.sin(pitch))
        self.rows = rows

    def _oval(self, track):
        size = (round(2 * self.margin * self.pixels_per_meter),
                round((track.straight + 2 * self.margin) * self.pixels_per_meter))
        rows, cols = np.indices(size, dtype=np.float32)
        x = cols / self.pixels_per_meter - self.margin
        y = rows / self.pixels_per_meter - self.margin
        along, offset = track.coordinates(x, y)
        spacing = track.length / round(track.length / 0.18)
        dashes = (along % spacing < 0.084) & (np.abs(offset) < 0.021)
        edges = np.abs(np.abs(offset) - (LANE_WIDTH / 2 - 0.012)) < 0.013
        road = np.abs(offset) <= LANE_WIDTH / 2
        seam = (y % 0.22 < 0.008) | ((x + 0.55 * np.floor(y / 0.22)) % 1.15 < 0.009)
        floor = 123 + 9 * np.sin(43 * y + 2 * np.sin(4 * x)) - 12 * seam
        paper = 220 + 8 * np.sin(1.9 * x + y) + 4 * np.sin(8 * y)
        value = np.where(road, np.where(dashes | edges, 32, paper), floor).astype(np.uint8)
        self.texture = np.stack((value, value, value), axis=-1)
        self.texture[:, :, 0] = np.where(road, value + 4, value - 14)
        self.texture[:, :, 2] = np.where(road, value - 6, value + 9)

    def render(self, car):
        cos_heading, sin_heading = math.cos(car.heading), math.sin(car.heading)
        x = car.x + (self.forward + 0.08) * cos_heading + self.right * sin_heading
        y = car.y + (self.forward + 0.08) * sin_heading - self.right * cos_heading
        texture_x = (x + self.margin) * self.pixels_per_meter
        texture_y = (y + self.margin) * self.pixels_per_meter
        frame = cv2.remap(self.texture, texture_x, texture_y, cv2.INTER_LINEAR, borderValue=(112, 124, 131))
        # Muted wall panels give the track a visible horizon without adding lane cues.
        panel = (car.heading + self.pan + math.tau) % (math.pi / 4)
        wall = (156 + self.rows * 0.20 - 9 * (panel < 0.018)).astype(np.uint8)
        above_floor = ~self.ground
        frame[above_floor] = np.stack((wall - 9, wall, wall + 5), axis=-1)[above_floor]
        return frame


def run_race(track_name, reverse, output, preview, lane_width=LANE_WIDTH):
    if track_name in ("paper", "paper-dec25"):
        from paper_track import PaperTrack, PaperController
        track = PaperTrack(lane_width, dec25=track_name == "paper-dec25")
        car = Car(*track.pose(reverse))
    else:
        track = Track(*TRACKS[track_name])
        car = Car(track.straight / 2, -track.radius, math.pi if reverse else 0)
    direction = -1 if reverse else 1
    camera = Camera(track)
    controller = PaperController() if track_name in ("paper", "paper-dec25") else Controller()
    previous_position, _ = track.coordinates(car.x, car.y)
    progress = 0.0
    minimum_clearance = track.clearance(car.x, car.y)
    lap_times = []
    lost_frames = 0
    frames = 0
    end_reason = "time limit"
    output.mkdir(parents=True, exist_ok=True)
    writers = []
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    start = perf_counter()

    try:
        for filename in ("fpv.mp4", "overlay.mp4"):
            writer = cv2.VideoWriter(str(output / filename), fourcc, FPS, (WIDTH, HEIGHT))
            writers.append(writer)
            if not writer.isOpened():
                raise ValueError(f"Could not open {output / filename}")

        with (output / "commands.csv").open("w", encoding="utf-8", newline="") as file:
            log = csv.writer(file)
            log.writerow(("time", "frame", "wheel", "speed"))
            for frame_number in range(RACE_SECONDS * FPS):
                time = frame_number / FPS
                frame = camera.render(car)
                path, wheel, speed = controller.update(frame)
                lost_frames += not path
                writers[0].write(frame)
                annotate(frame, path, wheel, speed)
                label = f"{time:05.2f}s   Laps {len(lap_times)}"
                cv2.putText(frame, label, (WIDTH - 168, 24), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (38, 38, 38), 2, cv2.LINE_AA)
                writers[1].write(frame)
                log.writerow((f"{time:.2f}", frame_number, f"{wheel:.2f}", f"{speed:.2f}"))
                frames += 1

                dt = 1 / (FPS * SUBSTEPS)
                for substep in range(SUBSTEPS):
                    car.step(wheel, speed, dt)
                    clearance = track.clearance(car.x, car.y)
                    minimum_clearance = min(minimum_clearance, clearance)
                    if clearance < 0:
                        end_reason = "left lane"
                        break

                    position, _ = track.coordinates(car.x, car.y)
                    delta = (position - previous_position + track.length / 2) % track.length - track.length / 2
                    progress += direction * delta
                    previous_position = position
                    if progress >= (len(lap_times) + 1) * track.length:
                        lap_times.append(round(time + (substep + 1) * dt, 2))

                if preview:
                    cv2.imshow("Autonomous FPV race", frame)
                    delay = max(1, round(1000 * (start + frames / FPS - perf_counter())))
                    if cv2.waitKey(delay) & 0xFF in (27, ord("q")):
                        end_reason = "preview stopped"
                        break
                if end_reason == "left lane":
                    break
    finally:
        for writer in writers:
            writer.release()
        if preview:
            cv2.destroyAllWindows()

    result = {
        "track": track_name,
        "lane_width_m": lane_width if track_name in ("paper", "paper-dec25") else LANE_WIDTH,
        "direction": "reverse" if reverse else "forward",
        "track_length_m": round(track.length, 2),
        "simulated_seconds": frames / FPS,
        "recorded_frames": frames,
        "fps": FPS,
        "completed_laps": len(lap_times),
        "lap_crossings_s": lap_times,
        "minimum_clearance_m": round(minimum_clearance, 4),
        "lane_loss_frames": lost_frames,
        "end_reason": end_reason,
        "passed_one_lap": bool(lap_times and lap_times[0] < RACE_SECONDS),
    }
    summary = json.dumps(result, indent=2)
    (output / "results.json").write_text(summary + "\n", encoding="utf-8")
    print(summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--track", choices=[*TRACKS, "paper", "paper-dec25"], default="practice")
    parser.add_argument("--reverse", action="store_true", help="Drive the same track in the other direction")
    parser.add_argument("--out", type=Path, default=Path("output/simulation"))
    parser.add_argument("--preview", action="store_true", help="Show the FPV race at video speed")
    parser.add_argument("--lane-width", type=float, default=LANE_WIDTH, help="paper lane width in metres")
    args = parser.parse_args()
    if not .05 <= args.lane_width <= 1.5:
        parser.error("Expected a lane width between 0.05 and 1.5 metres")
    try:
        run_race(args.track, args.reverse, args.out, args.preview, args.lane_width)
    except (OSError, ValueError, cv2.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
