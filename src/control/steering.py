"""Adaptive PID steering controller with stateful latency predictor and hairpin control.

Combines:
1. Discrete PID on normalized lookahead lateral error (with filtered derivative
   protected against bursty Wi-Fi timestamps and integral anti-windup).
2. Feedforward from preview heading and curvature so bends initiate early.
3. Asymmetric left/right steering multiplier for RC cars with unequal mechanical lock.
4. Stateful plant-latency yaw predictor (continuously tracking effective steering & speed
   up to `now - latency_s`, then integrating pending yaw in `[now - latency_s, now]`),
   with `delay_comp_keep_error` so delay compensation never steers away from a line
   that is still far to one side.
5. Sure-turn coast protection (`coast_hold_turn`) + lost-lane turn-hold coasting so
   short dash dropouts or single-frame low-confidence estimates inside hairpins never
   unwind or flip an established turn.
6. Deadband, sight-distance, and sustained-lock hairpin speed scheduling (`long_turn_s`
   / `long_turn_speed`) for smooth, zero-exit cornering in both CW and CCW directions.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from statistics import median

from src.core import CarModelConfig, ControlConfig, DriveCommand, LaneObservation, TrackingState

_ERROR_PER_RAD = 0.766
_SURE_CONFIDENCE = 0.25
_LONG_TURN_LOCK = 0.70
_SPEED_CURVE_NORM: tuple[tuple[float, float], ...] = ((0.0, 0.0), (100.0, 1.0))


def _interp_curve(points: tuple[tuple[float, float], ...], x: float) -> float:
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / max(x1 - x0, 1e-6)
    return points[-1][1]


_MAX_STEP_S = 0.04


@dataclass(frozen=True)
class ControlDiagnostics:
    dt_s: float
    p_term: float
    i_term: float
    d_term: float
    preview_term: float
    delay_comp_rad: float
    holding_turn: bool


class _PendingYawEstimator:
    """Stateful bicycle-lag predictor separating already-seen motion from pending motion."""

    def __init__(self, car_cfg: CarModelConfig) -> None:
        self._cfg = car_cfg
        self._sent: deque[tuple[float, float, float]] = deque(maxlen=200)
        self.reset()

    def reset(self) -> None:
        self._sent.clear()
        self._time = float("-inf")
        self._steer = 0.0
        self._speed_mps = 0.0

    def record(self, timestamp: float, wheel: float, speed: float) -> None:
        self._sent.append((float(timestamp), float(wheel), float(speed)))

    def amend_last(self, wheel: float, speed: float) -> None:
        if self._sent:
            ts, _, _ = self._sent[-1]
            self._sent[-1] = (ts, float(wheel), float(speed))

    def _gross_speed(self, speed_pct: float) -> float:
        pct = max(0.0, min(100.0, speed_pct))
        return _interp_curve(_SPEED_CURVE_NORM, pct) * self._cfg.max_speed_mps

    def _steady_speed(self, speed_pct: float, lock: float) -> float:
        if speed_pct <= 0.0:
            return 0.0
        gross = self._gross_speed(speed_pct)
        drag = self._cfg.static_drag_mps + lock * self._cfg.steer_drag_mps
        return max(0.0, gross - drag)

    def _advance(self, wheel: float, speed_pct: float, duration: float) -> tuple[float, float]:
        """Advance internal (steer, speed_mps) by duration; return (yaw_rad, dist_m)."""
        if duration <= 0.0:
            return 0.0, 0.0
        yaw = 0.0
        dist = 0.0
        rem = min(duration, 1.0)
        while rem > 1e-6:
            dt = min(rem, _MAX_STEP_S)
            rem -= dt
            target_steer = (wheel - 50.0) / 50.0
            self._steer += (dt / (self._cfg.steer_tau_s + dt)) * (target_steer - self._steer)
            target_v = self._steady_speed(speed_pct, abs(self._steer))
            self._speed_mps += (dt / (self._cfg.speed_tau_s + dt)) * (target_v - self._speed_mps)
            curv = self._cfg.curvature_right if self._steer >= 0.0 else self._cfg.curvature_left
            yaw += curv * self._steer * self._speed_mps * dt
            dist += self._speed_mps * dt
        return yaw, dist

    def pending_motion(self, now: float) -> tuple[float, float]:
        """Return (pending_yaw_rad, pending_distance_m) in [now - latency_s, now]."""
        delay = self._cfg.latency_s
        if delay <= 0.0 or not self._sent:
            return 0.0, 0.0
        seen = now - delay

        # Advance persistent car state up to the timestamp shown in the latest camera frame.
        while len(self._sent) > 1 and self._sent[1][0] <= seen:
            start, w, s = self._sent.popleft()
            self._advance(w, s, self._sent[0][0] - max(start, self._time))
            self._time = self._sent[0][0]
        if self._sent and self._sent[0][0] < seen:
            start, w, s = self._sent[0]
            self._advance(w, s, seen - max(start, self._time))
            self._time = max(self._time, seen)

        # Simulate pending commands without mutating the caught-up baseline state.
        saved_steer, saved_speed = self._steer, self._speed_mps
        yaw_total = 0.0
        dist_total = 0.0
        items = list(self._sent)
        for idx, (start, w, s) in enumerate(items):
            end = items[idx + 1][0] if idx + 1 < len(items) else now
            dyaw, ddist = self._advance(w, s, end - max(start, seen))
            yaw_total += dyaw
            dist_total += ddist
        self._steer, self._speed_mps = saved_steer, saved_speed
        return yaw_total, dist_total

    def predicted_speed_after_pending(self, now: float) -> float:
        """Return modelled car speed (m/s) after commands already in flight take effect."""
        delay = self._cfg.latency_s
        if delay <= 0.0 or not self._sent:
            return self._speed_mps
        seen = now - delay
        saved_steer, saved_speed = self._steer, self._speed_mps
        items = list(self._sent)
        for idx, (start, w, s) in enumerate(items):
            end = items[idx + 1][0] if idx + 1 < len(items) else now
            self._advance(w, s, end - max(start, seen))
        end_speed = self._speed_mps
        self._steer, self._speed_mps = saved_steer, saved_speed
        return end_speed

    def throttle_for_net_speed(self, wanted_net_mps: float, lock: float) -> float:
        if wanted_net_mps <= 0.0:
            return 0.0
        gross = wanted_net_mps + self._cfg.static_drag_mps + lock * self._cfg.steer_drag_mps
        norm_g = gross / max(self._cfg.max_speed_mps, 0.05)
        inv = tuple((y, x) for x, y in _SPEED_CURVE_NORM)
        return max(0.0, min(100.0, _interp_curve(inv, norm_g)))


class AdaptivePidController:
    """Computes smooth, forward-only DriveCommand values from LaneObservation."""

    def __init__(self, control_cfg: ControlConfig, car_cfg: CarModelConfig) -> None:
        self._cfg = control_cfg
        self._car = car_cfg
        self._predictor = _PendingYawEstimator(car_cfg)
        self.reset()

    def reset(self) -> None:
        self._last_ts: float | None = None
        self._prev_error = 0.0
        self._integral = 0.0
        self._prev_deriv = 0.0
        self._last_wheel = 50.0 + self._cfg.steer_trim
        self._recent_wheels: deque[float] = deque(maxlen=5)
        self._sure_at: float | None = None
        self._sure_offset = 0.0
        self._lost_since: float | None = None
        self._lock_time = 0.0
        self._straight_time = 0.0
        self._last_diag: ControlDiagnostics | None = None
        self._predictor.reset()

    @property
    def last_diagnostics(self) -> ControlDiagnostics | None:
        return self._last_diag

    def notify_actual_command(self, cmd: DriveCommand) -> None:
        self._predictor.amend_last(cmd.wheel, cmd.speed)

    def _median_turn_offset(self) -> float:
        if not self._recent_wheels:
            return 0.0
        off = float(median(self._recent_wheels)) - (50.0 + self._cfg.steer_trim)
        return off if abs(off) >= self._cfg.turn_hold_min_offset else 0.0

    def compute(self, lane: LaneObservation, timestamp: float) -> DriveCommand:
        cfg = self._cfg
        ts = float(timestamp)
        if self._last_ts is None:
            dt = cfg.nominal_dt_s
        else:
            dt = max(cfg.dt_min_s, min(cfg.dt_max_s, ts - self._last_ts))
        self._last_ts = ts

        err = float(lane.lateral_error) if math.isfinite(lane.lateral_error) else 0.0
        err = max(-1.0, min(1.0, err))
        bias = float(lane.edge_bias) if lane.is_valid and math.isfinite(lane.edge_bias) else 0.0
        hdg = float(lane.preview_heading) if lane.is_valid and math.isfinite(lane.preview_heading) else 0.0
        curv = float(lane.curvature) if lane.is_valid and math.isfinite(lane.curvature) else 0.0
        preview_turn = float(lane.preview_turn) if lane.is_valid and math.isfinite(lane.preview_turn) else 0.0

        # Edge repulsion shifts only the proportional target; I and D track pure lane error.
        p_err = max(-1.0, min(1.0, err + bias))

        if lane.state == TrackingState.LOST:
            self._integral *= 0.5
            raw_deriv = 0.0
        else:
            self._integral += err * dt
            if cfg.ki > 0.0 and cfg.integral_limit > 0.0:
                cap = cfg.integral_limit / cfg.ki
                self._integral = max(-cap, min(cap, self._integral))
            else:
                self._integral = 0.0
            raw_deriv = (err - self._prev_error) / max(dt, cfg.derivative_min_dt_s)

        d_filt = cfg.derivative_alpha * raw_deriv + (1.0 - cfg.derivative_alpha) * self._prev_deriv
        p_term = cfg.kp * p_err
        i_term = max(-cfg.integral_limit, min(cfg.integral_limit, cfg.ki * self._integral))
        d_term = cfg.kd * d_filt

        # When displaced far toward a lane edge, never let an opposing heading overpower recovery to the lane.
        eff_hdg = hdg
        if err * hdg < 0.0 and abs(err) > 0.40:
            keep = max(0.0, 1.0 - (abs(err) - 0.40) / 0.35)
            eff_hdg = hdg * keep
        preview_term = cfg.preview_gain * eff_hdg + cfg.curvature_gain * curv

        offset = p_term + i_term + d_term + preview_term

        pending_yaw = 0.0
        pending_dist = 0.0
        if cfg.delay_comp > 0.0 and lane.is_valid:
            pending_yaw, pending_dist = self._predictor.pending_motion(ts)
            seen_offset = offset
            offset -= cfg.delay_comp * pending_yaw * (cfg.kp * _ERROR_PER_RAD + cfg.preview_gain * (4.0 / math.pi))
            # Never let latency compensation steer away from a lane that is still far to one side.
            if abs(err) > cfg.delay_comp_keep_error and seen_offset * err > 0.0:
                offset = max(0.0, offset) if err > 0.0 else min(0.0, offset)

        if offset < 0.0:
            offset *= cfg.left_steer_gain
        else:
            offset *= cfg.right_steer_gain

        # Turn-hold coasting bridges short dash gaps inside sharp curves.
        holding_turn = False
        lost_for = 0.0
        if lane.state != TrackingState.LOST:
            self._lost_since = None
            held = self._median_turn_offset()
            if lane.state == TrackingState.HOLDING and held * offset >= 0.0 and abs(held) > abs(offset):
                offset = held
                holding_turn = True
        else:
            if self._lost_since is None:
                self._lost_since = ts
            lost_for = ts - self._lost_since
            held = self._median_turn_offset()
            if held != 0.0 and 0.0 <= lost_for <= cfg.turn_hold_s:
                fade = 1.0 - (1.0 - cfg.turn_hold_decay) * (lost_for / max(cfg.turn_hold_s, 1e-3))
                offset = held * fade
                holding_turn = True
            else:
                offset = 0.0

        # Sure-turn memory: prevent a brief low-confidence frame from unwinding an active turn.
        if cfg.coast_hold_turn > 0.0 and lane.is_valid:
            if lane.state == TrackingState.TRACKING and lane.confidence >= _SURE_CONFIDENCE:
                self._sure_at = ts
                self._sure_offset = max(-50.0, min(50.0, offset))
            elif self._sure_at is not None and 0.0 <= (ts - self._sure_at) <= cfg.coast_hold_s:
                turn = self._sure_offset
                if turn * err >= 0.0 and abs(turn) >= cfg.coast_hold_turn and offset * turn < turn * turn:
                    offset = turn

        target_wheel = max(0.0, min(100.0, 50.0 + cfg.steer_trim + offset))
        delta = target_wheel - self._last_wheel
        if abs(delta) > cfg.max_wheel_step:
            wheel = self._last_wheel + math.copysign(cfg.max_wheel_step, delta)
        else:
            wheel = target_wheel
        wheel = max(0.0, min(100.0, wheel))

        steer_norm = abs(wheel - (50.0 + cfg.steer_trim)) / 50.0
        steer_norm = min(1.0, max(0.0, steer_norm))

        # Adaptive speed scheduling: deadband on straights, early preview braking, hairpin lock limit.
        if holding_turn and lane.state == TrackingState.LOST:
            speed = cfg.lost_hold_speed
        elif lane.state == TrackingState.LOST:
            if cfg.lost_speed <= 0.0:
                speed = 0.0
            else:
                over = max(0.0, lost_for - cfg.turn_hold_s) if cfg.turn_hold_s > 0.0 else 0.0
                ramp = max(0.0, 1.0 - over / 0.30) if over > 0.0 else 1.0
                speed = cfg.lost_speed * ramp
        elif lane.state == TrackingState.HOLDING:
            speed = cfg.lost_hold_speed
        else:
            curv_norm = cfg.curvature_speed_weight * abs(curv)
            prev_norm = cfg.preview_speed_weight * max(abs(hdg), preview_turn)
            turn_factor = min(1.0, max(steer_norm, abs(err), curv_norm, prev_norm))
            dead = min(0.85, max(0.0, cfg.speed_deadband))
            demand = max(0.0, turn_factor - dead) / max(1.0 - dead, 1e-3)
            speed = cfg.max_speed - (demand ** cfg.speed_power) * (cfg.max_speed - cfg.min_speed)

            if cfg.turn_throttle_boost > 0.0:
                # Left turns have a wider turning radius; use gentler boost on hard left lock so it doesn't push wide.
                is_left = (wheel - (50.0 + cfg.steer_trim)) < -5.0
                boost = cfg.turn_throttle_boost * (0.45 if is_left else 1.0)
                speed += boost * steer_norm

            # Physics-aware sight-distance braking when approaching a crossing outer border.
            if cfg.sight_turn_speed_mps > 0.0 and lane.clear_ahead_z > 0.0:
                free_m = max(0.0, lane.clear_ahead_z * cfg.sight_camera_height_m - pending_dist)
                max_safe_mps = cfg.sight_turn_speed_mps + free_m / max(self._car.speed_tau_s, 0.05)
                pred_v = self._predictor.predicted_speed_after_pending(ts)
                wanted_v = self._predictor._steady_speed(speed, steer_norm)
                if max_safe_mps < wanted_v:
                    sight_throttle = self._predictor.throttle_for_net_speed(max_safe_mps, steer_norm)
                    # Only cut below min_speed when actually carrying excess momentum into the turn.
                    if pred_v <= cfg.sight_turn_speed_mps * 1.15:
                        sight_throttle = max(sight_throttle, cfg.min_speed * 0.75)
                    speed = min(speed, sight_throttle)

            # Sustained full-lock hairpin slowdown (activates earlier on left turns where R_min is wider).
            is_left_lock = (wheel - (50.0 + cfg.steer_trim)) < 0.0 and steer_norm >= _LONG_TURN_LOCK
            lock_step = (1.35 * dt) if is_left_lock else (dt if steer_norm >= _LONG_TURN_LOCK else -2.0 * dt)
            if cfg.long_turn_s > 0.0:
                self._lock_time = min(2.0 * cfg.long_turn_s, max(0.0, self._lock_time + lock_step))
                if self._lock_time > cfg.long_turn_s:
                    share = min(1.0, self._lock_time / cfg.long_turn_s - 1.0)
                    speed -= share * max(0.0, speed - cfg.long_turn_speed)
            # Traction governor: saturated left lock (R_min ~ 14 cm) with the car still far outside
            # the lane means the car is understeering; slow down so the tyres can bite and recover.
            if cfg.understeer_speed > 0.0 and steer_norm >= 0.85 and wheel < 50.0 + cfg.steer_trim and err < -cfg.understeer_err:
                speed = min(speed, cfg.understeer_speed)
            # Require 0.12s (~3 frames) of confirmed straight track before opening high-speed throttle
            # so brief 1-2 frame dash-chain dropouts between linked S/C-bend turns never surge throttle.
            if turn_factor < 0.24:
                self._straight_time = min(1.0, self._straight_time + dt)
            else:
                self._straight_time = 0.0
            if self._straight_time < 0.12:
                speed = min(speed, cfg.min_speed + 14.0)
            speed = min(cfg.max_speed, speed)

        if lane.state == TrackingState.LOST:
            self._lock_time = max(0.0, self._lock_time - 2.0 * dt)
            self._straight_time = 0.0

        cmd = DriveCommand(wheel=wheel, speed=speed).clamped()
        self._prev_error = err
        self._prev_deriv = d_filt
        self._last_wheel = cmd.wheel
        if lane.state == TrackingState.TRACKING:
            self._recent_wheels.append(cmd.wheel)
        self._predictor.record(ts, cmd.wheel, cmd.speed)
        self._last_diag = ControlDiagnostics(
            dt_s=dt,
            p_term=p_term,
            i_term=i_term,
            d_term=d_term,
            preview_term=preview_term,
            delay_comp_rad=pending_yaw,
            holding_turn=holding_turn,
        )
        return cmd
