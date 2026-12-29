"""Canonical domain types, configuration, and backend ports for APEX v2."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
import json
import math
from pathlib import Path
from typing import Any

import numpy as np


class TrackingState(str, Enum):
    TRACKING = "tracking"
    HOLDING = "holding"
    LOST = "lost"


class SurfacePolarity(str, Enum):
    DARK_ON_LIGHT = "dark_on_light"
    LIGHT_ON_DARK = "light_on_dark"


@dataclass(frozen=True)
class FramePacket:
    """Single video frame coming from any backend (video, sim, or live RC camera)."""

    timestamp: float
    frame_idx: int
    image: np.ndarray


@dataclass(frozen=True)
class DriveCommand:
    """Normalized driving command shared across simulator and real car.

    wheel: [0.0, 100.0] where 50.0 = straight, < 50 = left, > 50 = right.
    speed: [0.0, 100.0] where 0.0 = stopped, 100.0 = max configured throttle.
    """

    wheel: float = 50.0
    speed: float = 0.0

    def clamped(self) -> DriveCommand:
        w = float(self.wheel)
        s = float(self.speed)
        if not (math.isfinite(w) and math.isfinite(s)):
            raise ValueError(f"Non-finite command: wheel={self.wheel!r}, speed={self.speed!r}")
        return DriveCommand(wheel=max(0.0, min(100.0, w)), speed=max(0.0, min(100.0, s)))

    @classmethod
    def stop(cls) -> DriveCommand:
        return cls(wheel=50.0, speed=0.0)


@dataclass(frozen=True)
class LaneObservation:
    """Structured perception output for a single frame (zero ground-truth leakage)."""

    state: TrackingState
    lateral_error: float = 0.0
    preview_heading: float = 0.0
    curvature: float = 0.0
    edge_bias: float = 0.0
    preview_turn: float = 0.0
    clear_ahead_z: float = 0.0
    confidence: float = 0.0
    polarity: SurfacePolarity = SurfacePolarity.DARK_ON_LIGHT
    center_pixels: tuple[tuple[int, int], ...] = ()
    left_border_pixels: tuple[tuple[int, int], ...] = ()
    right_border_pixels: tuple[tuple[int, int], ...] = ()
    target_pixel: tuple[int, int] | None = None
    dash_count: int = 0
    note: str = ""

    @property
    def is_valid(self) -> bool:
        return self.state != TrackingState.LOST


@dataclass(frozen=True)
class VideoMeta:
    width: int
    height: int
    fps: float
    frame_count: int | None = None


class CarBackend(ABC):
    """Unified port implemented by simulators, recorded video, and the physical RC car."""

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def read_frame(self) -> FramePacket | None: ...

    @abstractmethod
    def send_command(self, command: DriveCommand) -> None: ...

    @abstractmethod
    def emergency_stop(self) -> None: ...

    @abstractmethod
    def metadata(self) -> VideoMeta: ...

    @abstractmethod
    def close(self) -> None: ...

    def __enter__(self) -> CarBackend:
        self.open()
        return self

    def __exit__(self, *args: object) -> None:
        self.close()


@dataclass
class CameraConfig:
    width: int = 640
    height: int = 360
    fps: float = 25.0
    horizon_ratio: float = 0.48
    focal_ratio: float = 0.50


@dataclass
class VisionConfig:
    work_width: int = 360
    roi_top: float = 0.55
    roi_bottom: float = 0.98
    roi_top_width_ratio: float = 0.85
    roi_bottom_width_ratio: float = 1.0
    lookahead_ratio: float = 0.48
    dash_preview_m: float = 0.0
    ground_pursuit: bool = False
    near_dash_weight: float = 0.0
    dash_length_m: float = 0.0
    paired_min_width_m: float = 0.0
    bend_preview_mix: float = 0.0
    num_scanlines: int = 8
    gating_width_ratio: float = 0.22
    blur_kernel: int = 5
    morph_width: int = 19
    border_kernel_height: int = 15
    border_min_width_ratio: float = 0.20
    gap_contrast_ratio: float = 0.58
    contrast_threshold: int = 23
    min_blob_area: int = 10
    max_blob_area: int = 1800
    max_dash_height_ratio: float = 0.48
    max_row_fill_ratio: float = 0.40
    min_lane_width_ratio: float = 0.18
    max_lane_width_ratio: float = 0.80
    min_z: float = 1.1
    max_z: float = 7.0
    max_dash_span_z: float = 1.85
    max_dash_width_px_ratio: float = 0.15
    max_chain_gap_z: float = 2.6
    min_chain_align: float = 0.30
    lookahead_z: float = 4.2
    dash_chain_z: float = 5.2
    turn_in_bias: float = 0.08
    turn_in_start_z: float = 4.4
    turn_in_left_extra_z: float = 1.60
    turn_in_full_z: float = 3.1
    wide_entry_bias: float = 0.16
    wide_entry_z: float = 9.0
    ema_alpha: float = 0.85
    max_err_rate: float = 7.2
    confirm_sweep: float = 0.40
    border_margin_z: float = 2.5
    border_clearance_x: float = 0.78
    max_edge_bias: float = 0.20
    max_error_jump: float = 0.30
    reacquire_frames: int = 3
    max_hold_frames: int = 6
    max_rail_only_frames: int = 50
    hold_decay: float = 0.92
    lost_decay: float = 0.80
    min_confidence: float = 0.25
    border_fallback: bool = True
    single_border_fallback: bool = True
    road_color_gate: bool = True
    road_color_tolerance: float = 50.0
    max_chroma_residual: float = 50.0
    polarity_mode: str = "auto"


@dataclass
class ControlConfig:
    kp: float = 62.0
    ki: float = 0.0
    kd: float = 5.2
    integral_limit: float = 15.0
    derivative_alpha: float = 0.55
    derivative_min_dt_s: float = 0.02
    dt_min_s: float = 0.005
    dt_max_s: float = 0.25
    nominal_dt_s: float = 0.04
    preview_gain: float = 78.0
    curvature_gain: float = 4.0
    left_steer_gain: float = 2.4
    right_steer_gain: float = 1.0
    steer_trim: float = 0.0
    max_wheel_step: float = 55.0
    min_speed: float = 36.0
    max_speed: float = 60.0
    long_turn_s: float = 0.22
    long_turn_speed: float = 34.0
    turn_throttle_boost: float = 6.0
    speed_deadband: float = 0.10
    lost_hold_speed: float = 20.5
    lost_speed: float = 0.0
    curvature_speed_weight: float = 1.30
    preview_speed_weight: float = 0.95
    steer_speed_weight: float = 0.50
    speed_power: float = 0.75
    turn_hold_s: float = 0.50
    turn_hold_min_offset: float = 10.0
    turn_hold_decay: float = 0.82
    coast_hold_turn: float = 12.0
    coast_hold_s: float = 0.28
    sight_brake_z: float = 3.8
    sight_turn_speed_mps: float = 0.12
    sight_camera_height_m: float = 0.052
    delay_comp: float = 1.15
    delay_comp_keep_error: float = 0.65
    # Traction governor: when the (weaker) left lock is saturated and the car still sits far
    # outside the lane, drop to this speed % until it recovers. 0 disables the governor.
    understeer_speed: float = 0.0
    understeer_err: float = 0.55


@dataclass
class CarModelConfig:
    latency_s: float = 0.13
    steer_tau_s: float = 0.12
    speed_tau_s: float = 0.42
    max_speed_mps: float = 0.74
    static_drag_mps: float = 0.085
    steer_drag_mps: float = 0.095
    curvature_left: float = 7.0
    curvature_right: float = 10.4
    wheelbase_m: float = 0.15
    min_throttle_byte: int = 138
    max_throttle_byte: int = 175
    stop_byte: int = 128
    steer_center_byte: int = 128
    steer_left_span: int = 64
    steer_right_span: int = 64
    udp_ip: str = "172.16.11.1"
    udp_port: int = 23458
    rtsp_url: str = "rtsp://172.16.11.1/live/ch00_1"


@dataclass
class SafetyConfig:
    frame_timeout_s: float = 0.30
    fault_timeout_s: float = 3.0
    max_consecutive_lost: int = 25
    heartbeat_s: float = 0.05
    stop_burst_count: int = 10
    stop_on_lost: bool = False
    resume_dash_frames: int = 0


@dataclass
class ApexConfig:
    name: str = "apex_v2_default"
    camera: CameraConfig = field(default_factory=CameraConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    car_model: CarModelConfig = field(default_factory=CarModelConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)

    def validate(self) -> ApexConfig:
        if not (0.0 <= self.vision.roi_top < self.vision.roi_bottom <= 1.0):
            raise ValueError("Invalid ROI bounds")
        if self.vision.work_width < 80:
            raise ValueError("work_width must be >= 80")
        if not 0.0 <= self.vision.bend_preview_mix <= 1.0:
            raise ValueError("bend_preview_mix must be in [0, 1]")
        for value in (self.vision.dash_preview_m, self.vision.dash_length_m,
                      self.vision.paired_min_width_m, self.vision.near_dash_weight):
            if not math.isfinite(value) or value < 0:
                raise ValueError("Dash and border parameters must be finite and nonnegative")
        if not (0.0 < self.vision.ema_alpha <= 1.0):
            raise ValueError("ema_alpha must be in (0, 1]")
        if not (0.0 <= self.control.min_speed <= self.control.max_speed <= 100.0):
            raise ValueError("Invalid speed range")
        if self.control.max_wheel_step <= 0.0:
            raise ValueError("max_wheel_step must be > 0")
        if self.safety.frame_timeout_s <= 0.0:
            raise ValueError("frame_timeout_s must be > 0")
        return self

    @classmethod
    def from_json(cls, path: str | Path) -> ApexConfig:
        raw: dict[str, Any] = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(
            name=str(raw.get("name", Path(path).stem)),
            camera=CameraConfig(**raw.get("camera", {})),
            vision=VisionConfig(**raw.get("vision", {})),
            control=ControlConfig(**raw.get("control", {})),
            car_model=CarModelConfig(**raw.get("car_model", {})),
            safety=SafetyConfig(**raw.get("safety", {})),
        ).validate()

    def to_json(self, path: str | Path) -> None:
        from dataclasses import asdict
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(asdict(self), indent=2) + "\n", encoding="utf-8")
