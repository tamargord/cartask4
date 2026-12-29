"""Closed-loop poster-board FPV simulator with multi-turn C-hairpin circuits.

Renders perspective camera views of physical-scale poster-board courses on a
tiled room floor and integrates calibrated byte-quantized steering/throttle
kinematics with actuation latency, optional RTSP YUV420p chroma subsampling,
and specular window glare. Only raw BGR frames and normalized commands cross
the CarBackend interface.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np

from src.core import CarBackend, CarModelConfig, DriveCommand, FramePacket, VideoMeta
from src.control.throttle import SigmaDeltaThrottle
from src.simulation.backends import _simulate_rtsp_yuv420_and_glare


def _build_closed_spline(
    start_xy: tuple[float, float],
    start_heading_rad: float,
    segments: list[tuple[str, float, float]],
    step_m: float = 0.004,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Build a dense C1-continuous closed centerline polyline from lines and arcs.

    Each entry in `segments` is either:
      - ("line", length_m, 0.0)
      - ("arc", signed_angle_rad, radius_m)  (negative angle = clockwise / right turn)
    """
    pts: list[tuple[float, float]] = []
    s_vals: list[float] = []
    x, y = start_xy
    theta = start_heading_rad
    s_acc = 0.0

    for kind, param, rad in segments:
        if kind == "line":
            length = float(param)
            n = max(2, int(round(length / step_m)))
            for k in range(n):
                frac = k / n
                pts.append((x + frac * length * math.cos(theta), y + frac * length * math.sin(theta)))
                s_vals.append(s_acc + frac * length)
            x += length * math.cos(theta)
            y += length * math.sin(theta)
            s_acc += length
        else:
            ang = float(param)
            r = float(rad)
            arc_len = abs(ang) * r
            n = max(4, int(round(arc_len / step_m)))
            turn_sign = 1.0 if ang >= 0.0 else -1.0
            cx = x - turn_sign * r * math.sin(theta)
            cy = y + turn_sign * r * math.cos(theta)
            for k in range(n):
                frac = k / n
                th = theta + frac * ang
                pts.append((cx + turn_sign * r * math.sin(th), cy - turn_sign * r * math.cos(th)))
                s_vals.append(s_acc + frac * arc_len)
            theta += ang
            x = cx + turn_sign * r * math.sin(theta)
            y = cy - turn_sign * r * math.cos(theta)
            s_acc += arc_len

    return np.asarray(pts, dtype=np.float64), np.asarray(s_vals, dtype=np.float64), float(s_acc)


def _c_hairpin_segments(
    long_straight: float,
    r_corner: float,
    r_hairpin: float,
    r_left: float,
    top_bot: float,
    indent: float,
) -> list[tuple[str, float, float]]:
    """6-turn C-hairpin circuit matching a 70x100 cm poster-board race course.

    Clockwise sequence:
      Long left straight -> 90-deg right -> top straight -> 180-deg tight right hairpin ->
      upper indent -> 90-deg left -> inner middle straight -> 90-deg left ->
      lower indent -> 180-deg tight right hairpin -> bottom straight -> 90-deg right.
    """
    total_height = long_straight + 2.0 * r_corner
    mid_straight = total_height - 4.0 * r_hairpin - 2.0 * r_left
    return [
        ("line", long_straight, 0.0),
        ("arc", -0.5 * math.pi, r_corner),
        ("line", top_bot, 0.0),
        ("arc", -math.pi, r_hairpin),
        ("line", indent, 0.0),
        ("arc", +0.5 * math.pi, r_left),
        ("line", mid_straight, 0.0),
        ("arc", +0.5 * math.pi, r_left),
        ("line", indent, 0.0),
        ("arc", -math.pi, r_hairpin),
        ("line", top_bot, 0.0),
        ("arc", -0.5 * math.pi, r_corner),
    ]


def _stadium_segments(straight: float, radius: float) -> list[tuple[str, float, float]]:
    return [
        ("line", straight, 0.0),
        ("arc", -math.pi, radius),
        ("line", straight, 0.0),
        ("arc", -math.pi, radius),
    ]


@dataclass(frozen=True)
class BoardCourse:
    pts: np.ndarray
    s_vals: np.ndarray
    length: float
    lane: float
    road_bgr: tuple[int, int, int]
    board_bounds: tuple[float, float, float, float]  # (xmin, ymin, xmax, ymax)
    spawn_s: float = 0.18

    def pose_at(self, s_query: float, direction: str) -> tuple[float, float, float]:
        s_mod = s_query % self.length
        idx = int(np.searchsorted(self.s_vals, s_mod)) % len(self.pts)
        nxt = (idx + 1) % len(self.pts)
        prv = (idx - 1) % len(self.pts)
        dx = float(self.pts[nxt, 0] - self.pts[prv, 0])
        dy = float(self.pts[nxt, 1] - self.pts[prv, 1])
        yaw = math.atan2(dy, dx)
        if direction == "ccw":
            yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
        return float(self.pts[idx, 0]), float(self.pts[idx, 1]), yaw

    def nearest(self, x: float, y: float) -> tuple[float, float]:
        d2 = (self.pts[:, 0] - x) ** 2 + (self.pts[:, 1] - y) ** 2
        idx = int(np.argmin(d2))
        return float(self.s_vals[idx]), math.sqrt(float(d2[idx]))


def _make_courses() -> dict[str, BoardCourse]:
    # 1. pink_70x100: 70x100 cm 6-turn C-hairpin poster board (two tight 180-deg hairpins + 2 left 90-deg turns)
    p_pts, p_s, p_len = _build_closed_spline(
        (0.10, 0.19),
        0.5 * math.pi,
        _c_hairpin_segments(long_straight=0.64, r_corner=0.10, r_hairpin=0.10, r_left=0.115, top_bot=0.31, indent=0.11),
    )
    # 2. white_70x100: 70x100 cm white multi-turn C-hairpin course
    w_pts, w_s, w_len = _build_closed_spline(
        (0.10, 0.19),
        0.5 * math.pi,
        _c_hairpin_segments(long_straight=0.64, r_corner=0.105, r_hairpin=0.102, r_left=0.118, top_bot=0.30, indent=0.10),
    )
    # 3. white_45x130: 45x130 cm narrow long stadium with tight R=13 cm hairpins
    n_pts, n_s, n_len = _build_closed_spline(
        (0.09, 0.21),
        0.5 * math.pi,
        _stadium_segments(straight=0.88, radius=0.13),
    )
    return {
        "pink_70x100": BoardCourse(p_pts, p_s, p_len, 0.16, (158, 106, 216), (-0.02, -0.02, 0.68, 1.04), spawn_s=0.15),
        "white_70x100": BoardCourse(w_pts, w_s, w_len, 0.16, (222, 225, 229), (-0.02, -0.02, 0.68, 1.04), spawn_s=0.15),
        "white_45x130": BoardCourse(n_pts, n_s, n_len, 0.155, (222, 225, 229), (-0.02, 0.02, 0.46, 1.32), spawn_s=0.22),
    }


BOARDS = _make_courses()


class BoardSimBackend(CarBackend):
    """Closed-loop perspective FPV simulator on poster-board courses."""

    FPS = 25
    W, H = 640, 360
    BODY_RADIUS = 0.015  # axle-core lane-containment margin (m)
    WHEEL_RADIUS = 0.036  # outer-tire line-touch check (m)

    def __init__(
        self,
        track_name: str = "pink_70x100",
        *,
        direction: str = "cw",
        duration_s: float = 60.0,
        car_model: CarModelConfig | None = None,
        rtsp_fidelity: bool = False,
        window_glare: bool = False,
        seed: int = 0,
        randomize: bool = False,
    ) -> None:
        if track_name not in BOARDS or direction not in ("cw", "ccw"):
            raise ValueError("Unknown poster-board track or direction")
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("Duration must be positive")
        self.board = BOARDS[track_name]
        self.name = track_name
        self.direction = direction
        self.frames = int(round(duration_s * self.FPS))
        self.cm = car_model or CarModelConfig()
        self.rtsp = rtsp_fidelity
        self.glare = window_glare
        self.seed = seed
        self.randomize = randomize

    def _render_board_texture(self) -> None:
        b = self.board
        self.ppm = 600
        self.margin = 0.45
        bx0, by0, bx1, by1 = b.board_bounds
        tex_w = int(round((bx1 + 2.0 * self.margin) * self.ppm))
        tex_h = int(round((by1 + 2.0 * self.margin) * self.ppm))

        # Neutral room tile floor with subtle tile grout lines outside the poster board.
        self.tex = np.full((tex_h, tex_w, 3), (128, 131, 135), dtype=np.uint8)
        tile_px = int(round(0.30 * self.ppm))
        self.tex[::tile_px, :] = (104, 107, 110)
        self.tex[:, ::tile_px] = (104, 107, 110)

        def to_px(xy: np.ndarray) -> np.ndarray:
            out = np.empty_like(xy, dtype=np.int32)
            out[:, 0] = np.rint((xy[:, 0] + self.margin) * self.ppm).astype(np.int32)
            out[:, 1] = np.rint((xy[:, 1] + self.margin) * self.ppm).astype(np.int32)
            return out

        p0 = (int(round((bx0 + self.margin) * self.ppm)), int(round((by0 + self.margin) * self.ppm)))
        p1 = (int(round((bx1 + self.margin) * self.ppm)), int(round((by1 + self.margin) * self.ppm)))
        cv2.rectangle(self.tex, p0, p1, b.road_bgr, -1)

        # Compute normal vectors along closed centerline to draw solid left/right borders.
        pts = b.pts
        tang = np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)
        tnorm = np.maximum(np.hypot(tang[:, 0], tang[:, 1]), 1e-9)[:, None]
        unit_t = tang / tnorm
        unit_n = np.column_stack([-unit_t[:, 1], unit_t[:, 0]])

        half = b.lane * 0.5
        stroke_px = max(2, int(round(0.0055 * self.ppm)))
        ink = (24, 22, 25)
        left_border = to_px(pts + half * unit_n)
        right_border = to_px(pts - half * unit_n)
        cv2.polylines(self.tex, [left_border], True, ink, stroke_px, cv2.LINE_AA)
        cv2.polylines(self.tex, [right_border], True, ink, stroke_px, cv2.LINE_AA)

        # Draw dashed centerline (4.5 cm dash, 4.5 cm gap).
        period = 0.090
        dash_on = (b.s_vals % period) < 0.045
        idx = 0
        n_pts = len(pts)
        while idx < n_pts:
            if not dash_on[idx]:
                idx += 1
                continue
            end = idx + 1
            while end < n_pts and dash_on[end]:
                end += 1
            if end - idx >= 2:
                cv2.polylines(self.tex, [to_px(pts[idx:end])], False, ink, stroke_px, cv2.LINE_AA)
            idx = end

    def open(self) -> None:
        b = self.board
        self.rng = np.random.default_rng(self.seed)
        spawn_s = b.spawn_s if self.direction == "cw" else (b.length - b.spawn_s) % b.length
        self.x, self.y, self.yaw = b.pose_at(spawn_s, self.direction)
        if self.randomize:
            self.x += float(self.rng.uniform(-0.008, 0.008))
            self.y += float(self.rng.uniform(-0.008, 0.008))
            self.yaw += float(self.rng.uniform(-0.05, 0.05))

        self.v = 0.0
        self.lock = 0.0
        self.idx = 0
        self.time = 0.0
        self.progress = 0.0
        self.laps: list[float] = []
        self.previous = b.nearest(self.x, self.y)[0]
        self.min_clearance = math.inf
        self.wheel_line_s = 0.0
        self.total_error = 0.0
        self.max_error = 0.0
        self.samples = 0
        self.departed = False
        self.stopped = False
        self._throttle = SigmaDeltaThrottle(self.cm)
        self.pending = deque([DriveCommand.stop()] * max(1, round(self.cm.latency_s * self.FPS)))

        self._render_board_texture()

        r, c = np.indices((self.H, self.W), dtype=np.float32)
        f = self.W * 0.39
        down = (r - self.H * 0.48) / f
        self.ground = down > 0.016
        dist = 0.048 / np.maximum(down, 0.016)
        self.forward = dist + 0.025
        self.right = dist * (c - (self.W - 1) * 0.5) / f

    def read_frame(self) -> FramePacket | None:
        if self.idx >= self.frames or self.departed or self.stopped:
            return None
        co, si = math.cos(self.yaw), math.sin(self.yaw)
        wx = self.x + self.forward * co + self.right * si
        wy = self.y + self.forward * si - self.right * co
        frame = cv2.remap(
            self.tex,
            ((wx + self.margin) * self.ppm).astype(np.float32),
            ((wy + self.margin) * self.ppm).astype(np.float32),
            cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(128, 131, 135),
        )
        frame[~self.ground] = (155, 158, 164)
        if self.randomize:
            frame = np.clip(
                frame.astype(np.float32) * self.rng.uniform(0.92, 1.08)
                + self.rng.normal(0.0, 1.5, frame.shape[:2])[:, :, None],
                0,
                255,
            ).astype(np.uint8)
        if self.rtsp or self.glare:
            frame = _simulate_rtsp_yuv420_and_glare(frame, glare=self.glare)
        packet = FramePacket(self.time, self.idx, frame)
        self.idx += 1
        return packet

    def send_command(self, command: DriveCommand) -> None:
        if self.departed or self.stopped:
            return
        self.pending.append(command.clamped())
        cmd = self.pending.popleft()
        cm = self.cm
        target_lock = (cmd.wheel - 50.0) / 50.0
        span = max(1, cm.max_throttle_byte - cm.min_throttle_byte)
        raw = self._throttle.next_byte(cmd.speed)
        gross = cm.max_speed_mps * (raw - cm.min_throttle_byte) / span if cmd.speed > 0.0 else 0.0
        dt = 1.0 / (self.FPS * 4)
        for _ in range(4):
            self.lock += (target_lock - self.lock) * min(1.0, dt / max(0.001, cm.steer_tau_s))
            target = max(0.0, gross - cm.static_drag_mps - cm.steer_drag_mps * abs(self.lock))
            self.v += (target - self.v) * min(1.0, dt / max(0.001, cm.speed_tau_s))
            k = cm.curvature_right if self.lock >= 0.0 else cm.curvature_left
            rotation = -self.v * k * self.lock * dt
            mid = self.yaw + rotation * 0.5
            self.x += self.v * dt * math.cos(mid)
            self.y += self.v * dt * math.sin(mid)
            self.yaw += rotation
            self.time += dt

            along, offset = self.board.nearest(self.x, self.y)
            clearance = self.board.lane * 0.5 - offset - self.BODY_RADIUS
            if offset > self.board.lane * 0.5 - self.WHEEL_RADIUS:
                self.wheel_line_s += dt
            self.min_clearance = min(self.min_clearance, clearance)
            self.total_error += offset
            self.max_error = max(self.max_error, offset)
            self.samples += 1
            if clearance < 0.0:
                self.departed = True
                break
            length = self.board.length
            delta = (along - self.previous + length * 0.5) % length - length * 0.5
            self.previous = along
            self.progress += delta if self.direction == "cw" else -delta
            if self.progress >= (len(self.laps) + 1) * length:
                self.laps.append(self.time)

    def emergency_stop(self) -> None:
        self.pending.clear()
        self.v = 0.0
        self.stopped = True

    def metadata(self) -> VideoMeta:
        return VideoMeta(self.W, self.H, self.FPS, self.frames)

    def close(self) -> None:
        self.emergency_stop()

    def report(self) -> dict[str, object]:
        return dict(
            source="poster_board_sim",
            track=self.name,
            direction=self.direction,
            sim_time_s=round(self.time, 2),
            laps_completed=len(self.laps),
            progress_laps=round(max(0.0, self.progress / self.board.length), 2),
            first_lap_s=round(self.laps[0], 2) if self.laps else None,
            best_lap_s=round(float(min(np.diff([0.0, *self.laps]))), 2) if self.laps else None,
            off_track_events=int(self.departed),
            wheel_over_line_s=round(self.wheel_line_s, 2),
            min_clearance_cm=round(100.0 * self.min_clearance, 2) if self.samples else None,
            mean_cte_mm=round(1000.0 * self.total_error / max(1, self.samples), 1),
            max_cte_mm=round(1000.0 * self.max_error, 1),
            failure_reason="footprint_left_lane" if self.departed else None,
            model="calibrated_bicycle_kinematics",
        )
