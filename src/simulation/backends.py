"""CarBackend implementations for recorded videos, local sim, and external board sim."""

from __future__ import annotations

import ast
import importlib
import math
from pathlib import Path
import sys
import types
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
        self._cap = cap

    def read_frame(self) -> FramePacket | None:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok:
            return None
        ts = self._idx / self._fps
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


# ---------------------------------------------------------------------------
# Minimal pure-stdlib YAML reader fallback used only if PyYAML is not installed
# when connecting to an external Autonomous-RC simulator checkout.
# ---------------------------------------------------------------------------

def _parse_yaml_scalar(token: str) -> Any:
    tok = token.strip()
    if tok == "" or tok.lower() in ("null", "~", "none"):
        return None
    if tok.lower() == "true":
        return True
    if tok.lower() == "false":
        return False
    if tok.startswith("[") and tok.endswith("]"):
        try:
            return ast.literal_eval(tok)
        except (SyntaxError, ValueError):
            pass
    if (tok.startswith('"') and tok.endswith('"')) or (tok.startswith("'") and tok.endswith("'")):
        return tok[1:-1]
    try:
        return int(tok)
    except ValueError:
        pass
    try:
        return float(tok)
    except ValueError:
        return tok


def _mini_yaml_load(stream: Any) -> Any:
    text = stream.read() if hasattr(stream, "read") else str(stream)
    lines: list[tuple[int, str]] = []
    for raw in text.splitlines():
        in_sq = in_dq = False
        cleaned_chars: list[str] = []
        for ch in raw:
            if ch == "'" and not in_dq:
                in_sq = not in_sq
            elif ch == '"' and not in_sq:
                in_dq = not in_dq
            elif ch == "#" and not in_sq and not in_dq:
                break
            cleaned_chars.append(ch)
        cleaned = "".join(cleaned_chars).rstrip()
        if not cleaned.strip():
            continue
        indent = len(cleaned) - len(cleaned.lstrip(" "))
        lines.append((indent, cleaned.lstrip(" ")))

    def parse_block(idx: int, min_indent: int) -> tuple[Any, int]:
        if idx >= len(lines):
            return None, idx
        if lines[idx][1].startswith("- "):
            arr: list[Any] = []
            while idx < len(lines) and lines[idx][0] == min_indent and lines[idx][1].startswith("- "):
                item = lines[idx][1][2:].strip()
                arr.append(_parse_yaml_scalar(item))
                idx += 1
            return arr, idx
        mapping: dict[Any, Any] = {}
        while idx < len(lines) and lines[idx][0] >= min_indent:
            indent, content = lines[idx]
            if indent < min_indent:
                break
            if content.startswith("- "):
                break
            if ":" not in content:
                idx += 1
                continue
            key_raw, rest = content.split(":", 1)
            key = _parse_yaml_scalar(key_raw)
            rest = rest.strip()
            idx += 1
            if rest == "":
                if idx < len(lines) and (
                    lines[idx][0] > indent
                    or (lines[idx][0] == indent and lines[idx][1].startswith("- "))
                ):
                    val, idx = parse_block(idx, lines[idx][0])
                else:
                    val = None
            else:
                val = _parse_yaml_scalar(rest)
            mapping[key] = val
        return mapping, idx

    if not lines:
        return {}
    result, _ = parse_block(0, lines[0][0])
    return result


def _ensure_yaml_available() -> None:
    try:
        importlib.import_module("yaml")
    except ModuleNotFoundError:
        shim = types.ModuleType("yaml")
        shim.safe_load = _mini_yaml_load  # type: ignore[attr-defined]
        sys.modules["yaml"] = shim


class ExternalBoardSimBackend(CarBackend):
    """Runs our own DrivingPipeline against an external Autonomous-RC simulator checkout.

    Strict blindfold: only pure BGR frames cross from the simulator into our pipeline,
    and only normalized DriveCommand(wheel, speed) values go back.
    """

    def __init__(
        self,
        ref_repo_path: str | Path,
        *,
        track_name: str = "pink_70x100",
        direction: str = "cw",
        duration_s: float = 60.0,
        config_file: str = "config.live_v8.yaml",
        seed: int = 0,
        randomize: bool = False,
        car_model: CarModelConfig | None = None,
        rtsp_fidelity: bool = False,
        window_glare: bool = False,
    ) -> None:
        self._repo = Path(ref_repo_path).resolve()
        if not (self._repo / "src" / "autonomous_rc").is_dir():
            raise FileNotFoundError(f"Autonomous-RC checkout not found at: {self._repo}")
        self._track_name = track_name
        self._direction = direction
        self._duration_s = float(duration_s)
        self._config_file = config_file
        self._seed = int(seed)
        self._randomize = bool(randomize)
        self._car_model = car_model
        self._rtsp_fidelity = bool(rtsp_fidelity)
        self._window_glare = bool(window_glare)
        self._backend: Any = None
        self._cmd_cls: Any = None
        self._max_frames = 0
        self._frame_idx = 0
        self._meta = VideoMeta(640, 360, 25.0, None)
        self._ended = False

    def open(self) -> None:
        _ensure_yaml_available()
        src_dir = str(self._repo / "src")
        if src_dir not in sys.path:
            sys.path.insert(0, src_dir)

        from dataclasses import replace
        from autonomous_rc.config import load_config
        from autonomous_rc.core.types import ControlCommand
        from autonomous_rc.simulation.backend import SimulatorBackend

        cfg_path = self._repo / self._config_file
        if not cfg_path.exists():
            cfg_path = self._repo / "config.yaml"
        app_cfg = load_config(cfg_path)
        sim_cfg = replace(
            app_cfg.simulation,
            duration_s=self._duration_s,
            tracks_manifest=str(self._repo / "sim_tracks.yaml"),
        )
        if self._car_model is not None:
            cm = self._car_model
            steer_cfg = replace(
                app_cfg.steering,
                center_byte=cm.steer_center_byte,
                min_byte=max(0, cm.steer_center_byte - cm.steer_left_span),
                max_byte=min(255, cm.steer_center_byte + cm.steer_right_span),
                left_max_offset=cm.steer_left_span,
                right_max_offset=cm.steer_right_span,
            )
            throt_cfg = replace(
                app_cfg.throttle,
                stop_byte=cm.stop_byte,
                min_effective_byte=cm.min_throttle_byte,
                max_effective_byte=cm.max_throttle_byte,
                speed_curve=(
                    (138.0, 0.0),
                    (143.0, 0.0),
                    (144.0, 0.14),
                    (145.0, 0.265),
                    (146.0, 0.315),
                    (147.0, 0.385),
                    (148.0, 0.455),
                    (149.0, 0.530),
                    (155.0, 0.650),
                    (175.0, 0.850),
                ),
            )
            sim_cfg = replace(sim_cfg, steer_center_error_pct=0.0)
            app_cfg = replace(app_cfg, steering=steer_cfg, throttle=throt_cfg, simulation=sim_cfg)
        # Resolve relative track image paths against the reference checkout.
        import yaml
        manifest_data = yaml.safe_load((self._repo / "sim_tracks.yaml").read_text(encoding="utf-8"))
        from autonomous_rc.simulation.tracks import build_track

        track_key = manifest_data.get("aliases", {}).get(self._track_name, self._track_name)
        entry = manifest_data["tracks"][track_key]
        img_path = self._repo / entry["image_path"] if entry.get("image_path") else None
        track = build_track(
            track_key,
            direction=self._direction,
            seed=self._seed,
            manifest_path=self._repo / "sim_tracks.yaml",
            track_image_path=img_path,
            save_previews=False,
        )

        self._cmd_cls = ControlCommand
        self._backend = SimulatorBackend(
            app_cfg,
            track_name=track_key,
            direction=self._direction,
            sim_cfg=sim_cfg,
            seed=self._seed,
            randomize=self._randomize,
            manifest_path=self._repo / "sim_tracks.yaml",
            track=track,
        )
        self._backend.open()
        m = self._backend.get_metadata()
        self._meta = VideoMeta(width=m.width, height=m.height, fps=m.fps, frame_count=m.frame_count)
        self._max_frames = int(m.frame_count or round(self._duration_s * m.fps))
        self._frame_idx = 0
        self._ended = False

    def read_frame(self) -> FramePacket | None:
        if self._backend is None or self._ended or self._frame_idx >= self._max_frames:
            return None
        ext_pkt = self._backend.read_frame()
        if ext_pkt is None:
            self._ended = True
            return None
        self._frame_idx += 1
        img = ext_pkt.image
        if self._rtsp_fidelity or self._window_glare:
            img = _simulate_rtsp_yuv420_and_glare(img, glare=self._window_glare)
        return FramePacket(timestamp=ext_pkt.timestamp, frame_idx=ext_pkt.frame_idx, image=img)

    def send_command(self, command: DriveCommand) -> None:
        if self._backend is None:
            return
        safe = command.clamped()
        self._backend.send_command(self._cmd_cls(wheel=safe.wheel, speed=safe.speed))

    def emergency_stop(self) -> None:
        if self._backend is not None:
            self._backend.emergency_stop()

    def metadata(self) -> VideoMeta:
        return self._meta

    def close(self) -> None:
        if self._backend is not None:
            self._backend.close()

    def report(self) -> dict[str, Any]:
        rep = self._backend.build_report()
        return {
            "source": "external_board_sim",
            "track": rep.track,
            "direction": rep.direction,
            "sim_time_s": round(rep.sim_time_s, 2),
            "laps_completed": rep.laps_completed,
            "progress_laps": round(rep.progress_laps, 2),
            "first_lap_s": round(rep.first_lap_time_s, 2) if rep.first_lap_time_s is not None else None,
            "best_lap_s": round(min(rep.lap_times_s), 2) if rep.lap_times_s else None,
            "off_track_events": rep.off_track_events,
            "off_track_seconds": round(rep.off_track_seconds, 2),
            "wheel_over_line_s": round(rep.wheel_over_line_seconds, 2),
            "min_wheel_clearance_cm": round(100.0 * rep.min_wheel_clearance_m, 2),
            "mean_cte_mm": round(1000.0 * rep.mean_cte_m, 1),
            "max_cte_mm": round(1000.0 * rep.max_cte_m, 1),
            "shortcut_events": rep.shortcut_events,
            "failure_reason": rep.failure_reason,
            "score": round(rep.score, 1),
        }
