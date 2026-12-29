"""Unified autonomous driving loop shared across video, simulator, and physical car."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from time import perf_counter

from src.control.steering import AdaptivePidController
from src.core import ApexConfig, CarBackend, DriveCommand, FramePacket, LaneObservation, TrackingState
from src.recording.session_logger import SessionLogger
from src.safety.supervisor import SafetySupervisor
from src.vision.lane_tracker import ContrastLaneTracker
from src.vision.visualizer import render_overlay


@dataclass(frozen=True)
class RunMetrics:
    total_frames: int
    tracked_frames: int
    holding_frames: int
    lost_frames: int
    tracking_pct: float
    avg_latency_ms: float
    max_latency_ms: float
    avg_fps: float
    steering_zigzag: float
    wheel_min: float
    wheel_max: float
    speed_min: float
    speed_max: float


class DrivingPipeline:
    """Backend-agnostic control loop: frame -> perceive -> control -> safety -> actuate."""

    def __init__(self, config: ApexConfig) -> None:
        self.config = config
        self.tracker = ContrastLaneTracker(config.vision, config.camera)
        self.controller = AdaptivePidController(config.control, config.car_model)
        self.supervisor = SafetySupervisor(config.safety)

    def reset(self) -> None:
        self.tracker.reset()
        self.controller.reset()
        self.supervisor.reset()

    def step(
        self,
        packet: FramePacket,
        *,
        draw: bool = False,
        fps: float = 0.0,
    ) -> tuple[LaneObservation, DriveCommand, object | None, float]:
        t0 = perf_counter()
        lane = self.tracker.detect(packet)
        raw_cmd = self.controller.compute(lane, packet.timestamp)
        safe_cmd, _ = self.supervisor.filter_command(raw_cmd, lane, packet.timestamp)
        if safe_cmd != raw_cmd:
            self.controller.notify_actual_command(safe_cmd)
        latency_ms = (perf_counter() - t0) * 1000.0
        overlay = (
            render_overlay(
                packet.image,
                lane,
                safe_cmd,
                fps=fps,
                horizon_ratio=self.config.camera.horizon_ratio,
            )
            if draw
            else None
        )
        return lane, safe_cmd, overlay, latency_ms

    def run(
        self,
        backend: CarBackend,
        *,
        max_frames: int | None = None,
        logger: SessionLogger | None = None,
        speed_cap: float = 100.0,
        cancelled: Callable[[], bool] | None = None,
        on_step: Callable[[FramePacket, LaneObservation, DriveCommand, object | None], bool] | None = None,
    ) -> RunMetrics:
        self.reset()
        total = tracked = holding = lost = 0
        latencies: list[float] = []
        wheels: list[float] = []
        speeds: list[float] = []
        zigzag = 0.0
        prev_wheel: float | None = None
        cap = max(0.0, min(100.0, float(speed_cap)))
        t_start = perf_counter()

        try:
            while max_frames is None or total < max_frames:
                packet = backend.read_frame()
                if packet is None:
                    break

                need_draw = logger is not None or on_step is not None
                elapsed = max(perf_counter() - t_start, 1e-6)
                fps = total / elapsed if total > 0 else 0.0
                lane, cmd, overlay, lat_ms = self.step(packet, draw=need_draw, fps=fps)

                if cmd.speed > cap:
                    cmd = DriveCommand(wheel=cmd.wheel, speed=cap)
                    self.controller.notify_actual_command(cmd)

                if cancelled and cancelled():
                    break
                backend.send_command(cmd)

                total += 1
                if lane.state == TrackingState.TRACKING:
                    tracked += 1
                elif lane.state == TrackingState.HOLDING:
                    holding += 1
                else:
                    lost += 1

                latencies.append(lat_ms)
                wheels.append(cmd.wheel)
                speeds.append(cmd.speed)
                if prev_wheel is not None:
                    zigzag += abs(cmd.wheel - prev_wheel)
                prev_wheel = cmd.wheel

                if logger is not None and overlay is not None:
                    logger.write(packet.timestamp, packet.frame_idx, packet.image, overlay, lane, cmd)

                if on_step is not None and not on_step(packet, lane, cmd, overlay):
                    break
        finally:
            backend.emergency_stop()

        wall = max(perf_counter() - t_start, 1e-6)
        avg_lat = sum(latencies) / len(latencies) if latencies else 0.0
        max_lat = max(latencies) if latencies else 0.0
        avg_zig = zigzag / max(1, total - 1)
        return RunMetrics(
            total_frames=total,
            tracked_frames=tracked,
            holding_frames=holding,
            lost_frames=lost,
            tracking_pct=(100.0 * tracked / total) if total else 0.0,
            avg_latency_ms=avg_lat,
            max_latency_ms=max_lat,
            avg_fps=total / wall,
            steering_zigzag=avg_zig,
            wheel_min=min(wheels) if wheels else 50.0,
            wheel_max=max(wheels) if wheels else 50.0,
            speed_min=min(speeds) if speeds else 0.0,
            speed_max=max(speeds) if speeds else 0.0,
        )
