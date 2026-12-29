"""CarBackend implementations for recorded videos and built-in local tracks."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from src.core import CarBackend, CarModelConfig, DriveCommand, FramePacket, VideoMeta


def _simulate_rtsp_yuv420_and_glare(frame: np.ndarray, *, glare: bool = False) -> np.ndarray:
    """Emulate real RTSP H.264 YUV420p (4:2:0) chroma subsampling and optional window glare."""
    h, w = frame.shape[:2]
    out = frame
    if glare:
        # Soft vertical window reflection band across upper-center road surface.
        xs = np.linspace(-1.0, 1.0, w, dtype=np.float32)[None, :]
        ys = np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None]
        band = np.exp(-0.5 * ((xs - 0.12) / 0.22) ** 2) * np.exp(-0.5 * ((ys - 0.58) / 0.18) ** 2)
        boost = (band * 38.0).astype(np.float32)[:, :, None]
        out = np.clip(out.astype(np.float32) + boost, 0, 255).astype(np.uint8)
    ycrcb = cv2.cvtColor(out, cv2.COLOR_BGR2YCrCb)
    y_ch, cr, cb = cv2.split(ycrcb)
    cr_sub = cv2.resize(cv2.resize(cr, (max(1, w // 2), max(1, h // 2)), interpolation=cv2.INTER_AREA), (w, h), interpolation=cv2.INTER_LINEAR)
    cb_sub = cv2.resize(cv2.resize(cb, (max(1, w // 2), max(1, h // 2)), interpolation=cv2.INTER_AREA), (w, h), interpolation=cv2.INTER_LINEAR)
    return cv2.cvtColor(cv2.merge([y_ch, cr_sub, cb_sub]), cv2.COLOR_YCrCb2BGR)


class VideoFileBackend(CarBackend):
    """Plays back a recorded FPV video through the exact same DrivingPipeline."""

    def __init__(self, path: str | Path, fallback_fps: float = 25.0) -> None:
        self._path = Path(path)
        self._fallback_fps = float(fallback_fps)
        self._cap: cv2.VideoCapture | None = None
        self._idx = 0
        self._fps = self._fallback_fps
        self._w = 0
        self._h = 0
        self._count: int | None = None

    def open(self) -> None:
        cap = cv2.VideoCapture(str(self._path))
        if not cap.isOpened():
            raise ValueError(f"Cannot open video file: {self._path}")
        fps = float(cap.get(cv2.CAP_PROP_FPS))
        self._fps = fps if 1.0 <= fps <= 120.0 else self._fallback_fps
        self._w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self._h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        raw_n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self._count = raw_n if raw_n > 0 else None
        self._idx = 0
        self._previous_pts = -1.0
        self._cap = cap

    def read_frame(self) -> FramePacket | None:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok:
            return None
        # Preserve the intervals in variable-rate race exports when available.
        ts = float(self._cap.get(cv2.CAP_PROP_POS_MSEC)) / 1000.0
        if not np.isfinite(ts) or ts <= self._previous_pts:
            ts = max(self._idx / self._fps, self._previous_pts + 1.0 / self._fps)
        self._previous_pts = ts
        pkt = FramePacket(timestamp=ts, frame_idx=self._idx, image=frame)
        self._idx += 1
        return pkt

    def send_command(self, command: DriveCommand) -> None:
        return None

    def emergency_stop(self) -> None:
        return None

    def metadata(self) -> VideoMeta:
        return VideoMeta(width=self._w, height=self._h, fps=self._fps, frame_count=self._count)

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


class LocalSimBackend(CarBackend):
    """Wraps cartask4's existing oval simulator under a strict blindfold contract."""

    def __init__(self, track_name: str = "practice", duration_s: float = 60.0, reverse: bool = False) -> None:
        from simulator import Camera, Car, FPS, SUBSTEPS, TRACKS, Track

        if track_name not in TRACKS:
            raise ValueError(f"Unknown local track '{track_name}'. Choose from: {sorted(TRACKS)}")
        self._track_cls = Track
        self._car_cls = Car
        self._camera_cls = Camera
        self._track_params = TRACKS[track_name]
        self.track_name = track_name
        self._fps = float(FPS)
        self._substeps = int(SUBSTEPS)
        self._duration_s = float(duration_s)
        self._reverse = bool(reverse)
        self._dt = 1.0 / self._fps
        self._max_frames = int(round(self._duration_s * self._fps))

        self._track: Any = None
        self._camera: Any = None
        self._car: Any = None
        self._last_cmd = DriveCommand.stop()
        self._frame_idx = 0
        self._sim_time = 0.0
        self._prev_along = 0.0
        self._progress = 0.0
        self._departed = False
        self._min_clearance = math.inf
        self._lap_times: list[float] = []
        self._last_lap_t = 0.0
        self._cte_sum = 0.0
        self._cte_max = 0.0
        self._samples = 0

    def open(self) -> None:
        self._track = self._track_cls(*self._track_params)
        self._camera = self._camera_cls(self._track)
        heading = math.pi if self._reverse else 0.0
        self._car = self._car_cls(self._track.straight * 0.5, -self._track.radius, heading)
        along, _ = self._track.coordinates(self._car.x, self._car.y)
        self._prev_along = float(along)
        self._progress = 0.0
        self._departed = False
        self._min_clearance = math.inf
        self._lap_times = []
        self._last_lap_t = 0.0
        self._cte_sum = 0.0
        self._cte_max = 0.0
        self._samples = 0
        self._frame_idx = 0
        self._sim_time = 0.0
        self._last_cmd = DriveCommand.stop()

    def read_frame(self) -> FramePacket | None:
        if self._departed or self._frame_idx >= self._max_frames:
            return None
        frame = self._camera.render(self._car)
        pkt = FramePacket(timestamp=self._sim_time, frame_idx=self._frame_idx, image=frame)
        self._frame_idx += 1
        return pkt

    def send_command(self, command: DriveCommand) -> None:
        safe = command.clamped()
        self._last_cmd = safe
        sub_dt = self._dt / self._substeps
        track_len = self._track.length
        for _ in range(self._substeps):
            self._car.step(safe.wheel, safe.speed, sub_dt)
            self._sim_time += sub_dt
            clearance = float(self._track.clearance(self._car.x, self._car.y))
            self._min_clearance = min(self._min_clearance, clearance)
            if clearance < 0.0:
                self._departed = True
                break
            along, offset = self._track.coordinates(self._car.x, self._car.y)
            abs_off = abs(float(offset))
            self._cte_sum += abs_off
            self._cte_max = max(self._cte_max, abs_off)
            self._samples += 1
            delta = float(along) - self._prev_along
            if delta > 0.5 * track_len:
                delta -= track_len
            elif delta < -0.5 * track_len:
                delta += track_len
            self._prev_along = float(along)
            self._progress += -delta if self._reverse else delta
            if self._progress >= (len(self._lap_times) + 1) * track_len:
                self._lap_times.append(round(self._sim_time - self._last_lap_t, 3))
                self._last_lap_t = self._sim_time

    def emergency_stop(self) -> None:
        self._last_cmd = DriveCommand.stop()

    def metadata(self) -> VideoMeta:
        return VideoMeta(width=640, height=360, fps=self._fps, frame_count=self._max_frames)

    def close(self) -> None:
        return None

    def report(self) -> dict[str, Any]:
        track_len = float(self._track.length) if self._track is not None else 1.0
        return {
            "source": "local_sim",
            "track": self.track_name,
            "direction": "ccw" if self._reverse else "cw",
            "sim_time_s": round(self._sim_time, 2),
            "laps_completed": len(self._lap_times),
            "progress_laps": round(max(0.0, self._progress / track_len), 2),
            "first_lap_s": self._lap_times[0] if self._lap_times else None,
            "best_lap_s": min(self._lap_times) if self._lap_times else None,
            "off_track_events": 1 if self._departed else 0,
            "min_clearance_cm": round(100.0 * self._min_clearance, 2) if math.isfinite(self._min_clearance) else 0.0,
            "mean_cte_mm": round(1000.0 * self._cte_sum / max(1, self._samples), 1),
            "max_cte_mm": round(1000.0 * self._cte_max, 1),
        }


