"""Safety supervisor: stale-frame detection, lost-lane watchdog, and latched E-stop."""

from __future__ import annotations

from dataclasses import dataclass

from src.core import DriveCommand, LaneObservation, SafetyConfig, TrackingState


@dataclass(frozen=True)
class SafetyStatus:
    tripped: bool
    reason: str
    estop_latched: bool
    consecutive_lost: int


class SafetySupervisor:
    """Validates every command before it reaches an actuator or simulator."""

    def __init__(self, cfg: SafetyConfig) -> None:
        self._cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._estop = False
        self._trip_reason = ""
        self._last_frame_ts: float | None = None
        self._consecutive_lost = 0
        self._recovering = False
        self._confirmed = 0

    @property
    def estop_latched(self) -> bool:
        return self._estop

    def trigger_estop(self, reason: str = "manual_estop") -> None:
        self._estop = True
        self._trip_reason = reason

    def rearm(self) -> None:
        self._estop = False
        self._trip_reason = ""
        self._consecutive_lost = 0

    def filter_command(
        self,
        cmd: DriveCommand,
        lane: LaneObservation,
        frame_ts: float,
        now_ts: float | None = None,
    ) -> tuple[DriveCommand, SafetyStatus]:
        if self._estop:
            return DriveCommand.stop(), SafetyStatus(
                True, self._trip_reason or "estop_latched", True, self._consecutive_lost
            )

        if now_ts is not None and (now_ts - frame_ts) > self._cfg.frame_timeout_s:
            return DriveCommand.stop(), SafetyStatus(
                True, "stale_frame", False, self._consecutive_lost
            )

        if lane.state == TrackingState.LOST:
            self._consecutive_lost += 1
            self._recovering = self._cfg.stop_on_lost and self._cfg.resume_dash_frames > 0
            self._confirmed = 0
        else:
            self._consecutive_lost = 0

        if lane.state == TrackingState.LOST and self._cfg.stop_on_lost:
            return DriveCommand.stop(), SafetyStatus(
                True, "lane_not_verified", False, self._consecutive_lost
            )

        if self._consecutive_lost >= self._cfg.max_consecutive_lost:
            return DriveCommand.stop(), SafetyStatus(
                True, "lane_lost_timeout", False, self._consecutive_lost
            )

        if self._recovering:
            centered = (lane.state == TrackingState.TRACKING and lane.dash_count >= 2
                        and abs(lane.lateral_error) < 0.65)
            self._confirmed = self._confirmed + 1 if centered else 0
            if self._confirmed < self._cfg.resume_dash_frames:
                return DriveCommand.stop(), SafetyStatus(True, "confirm_centerline", False, 0)
            self._recovering = False
        self._last_frame_ts = frame_ts
        try:
            safe = cmd.clamped()
        except ValueError:
            return DriveCommand.stop(), SafetyStatus(
                True, "invalid_command", False, self._consecutive_lost
            )

        return safe, SafetyStatus(False, "", False, self._consecutive_lost)
