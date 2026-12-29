"""Unit and integration tests for the modular APEX v2 pipeline."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

from src.control.steering import AdaptivePidController
from src.core import (
    ApexConfig,
    CarModelConfig,
    ControlConfig,
    DriveCommand,
    FramePacket,
    LaneObservation,
    SurfacePolarity,
    TrackingState,
    VisionConfig,
    CameraConfig,
)
from src.pipeline import DrivingPipeline
from src.safety.supervisor import SafetySupervisor
from src.simulation.backends import LocalSimBackend
from src.vision.lane_tracker import ContrastLaneTracker


def _synthetic_road(
    bg_bgr: tuple[int, int, int],
    mark_bgr: tuple[int, int, int],
    *,
    dash_shift_px: float = 0.0,
    curve_px: float = 0.0,
    borders: bool = True,
) -> np.ndarray:
    """Create a 640x360 synthetic FPV frame with dashes and optional solid borders."""
    h, w = 360, 640
    img = np.full((h, w, 3), bg_bgr, dtype=np.uint8)
    # Plain horizon strip above road.
    img[:175, :] = (130, 130, 130)
    for idx, y in enumerate(range(195, 355, 28)):
        t = (355.0 - y) / 160.0
        cx = int(round(w * 0.5 + dash_shift_px + curve_px * (t ** 2)))
        dh = max(6, int(round(18 - 10 * t)))
        dw = max(4, int(round(12 - 6 * t)))
        cv2.rectangle(img, (cx - dw // 2, y - dh // 2), (cx + dw // 2, y + dh // 2), mark_bgr, -1)
    if borders:
        for side in (-1, 1):
            pts = []
            for y in range(185, 360, 12):
                t = (355.0 - y) / 170.0
                half_w = 240.0 * (1.0 - 0.62 * t)
                x = int(round(w * 0.5 + side * half_w + curve_px * (t ** 2)))
                pts.append([x, y])
            cv2.polylines(img, [np.array(pts, dtype=np.int32)], False, mark_bgr, 5, cv2.LINE_AA)
    return img


def test_config_loads_and_validates() -> None:
    cfg = ApexConfig.from_json(Path("configs/apex_v2.json"))
    assert cfg.vision.work_width >= 80
    assert cfg.control.min_speed <= cfg.control.max_speed


def test_detector_tracks_white_pink_and_dark_surfaces() -> None:
    cam = CameraConfig()
    vis = VisionConfig()
    cases = [
        ((235, 235, 235), (25, 25, 25), SurfacePolarity.DARK_ON_LIGHT),  # white board
        ((165, 135, 225), (30, 20, 30), SurfacePolarity.DARK_ON_LIGHT),  # pink board
        ((40, 42, 46), (235, 235, 235), SurfacePolarity.LIGHT_ON_DARK),  # dark mat
    ]
    for bg, mark, expected_pol in cases:
        tracker = ContrastLaneTracker(vis, cam)
        frame = _synthetic_road(bg, mark, dash_shift_px=0.0)
        obs = None
        for i in range(8):
            obs = tracker.detect(FramePacket(timestamp=i * 0.04, frame_idx=i, image=frame))
        assert obs is not None
        assert obs.state == TrackingState.TRACKING
        assert obs.polarity == expected_pol
        assert abs(obs.lateral_error) < 0.20
        assert obs.dash_count >= 2


def test_detector_detects_left_and_right_offsets() -> None:
    cam = CameraConfig()
    vis = VisionConfig()
    left_tracker = ContrastLaneTracker(vis, cam)
    right_tracker = ContrastLaneTracker(vis, cam)
    left_obs = left_tracker.detect(
        FramePacket(0.0, 0, _synthetic_road((235, 235, 235), (20, 20, 20), dash_shift_px=-70))
    )
    right_obs = right_tracker.detect(
        FramePacket(0.0, 0, _synthetic_road((235, 235, 235), (20, 20, 20), dash_shift_px=70))
    )
    assert left_obs.lateral_error < -0.15
    assert right_obs.lateral_error > 0.15


def test_detector_holds_then_loses_lane_when_blank() -> None:
    cam = CameraConfig()
    vis = VisionConfig(max_hold_frames=3)
    tracker = ContrastLaneTracker(vis, cam)
    good = _synthetic_road((230, 230, 230), (20, 20, 20))
    blank = np.full((360, 640, 3), 230, dtype=np.uint8)
    assert tracker.detect(FramePacket(0.0, 0, good)).state == TrackingState.TRACKING
    obs_hold = tracker.detect(FramePacket(0.04, 1, blank))
    assert obs_hold.state == TrackingState.HOLDING
    for i in range(2, 6):
        obs_lost = tracker.detect(FramePacket(i * 0.04, i, blank))
    assert obs_lost.state == TrackingState.LOST
    assert obs_lost.confidence == 0.0


def test_pid_direction_asymmetry_and_turn_hold() -> None:
    ctl_cfg = ControlConfig(kp=60.0, kd=2.0, preview_gain=20.0, left_steer_gain=1.5, right_steer_gain=1.0, delay_comp=0.0)
    car_cfg = CarModelConfig(latency_s=0.0)
    ctl = AdaptivePidController(ctl_cfg, car_cfg)

    left_cmd = ctl.compute(LaneObservation(TrackingState.TRACKING, lateral_error=-0.3), 0.0)
    assert left_cmd.wheel < 50.0
    left_delta = 50.0 - left_cmd.wheel

    ctl.reset()
    right_cmd = ctl.compute(LaneObservation(TrackingState.TRACKING, lateral_error=0.3), 0.0)
    assert right_cmd.wheel > 50.0
    right_delta = right_cmd.wheel - 50.0
    assert left_delta > right_delta

    # Feed several strong right turns, then drop the lane briefly -> should hold right turn.
    ctl.reset()
    for i in range(5):
        ctl.compute(LaneObservation(TrackingState.TRACKING, lateral_error=0.45, preview_heading=0.3), i * 0.04)
    coast = ctl.compute(LaneObservation(TrackingState.LOST), 0.20)
    assert coast.wheel > 55.0
    assert coast.speed == ctl_cfg.lost_hold_speed
    after_hold = ctl.compute(LaneObservation(TrackingState.LOST), 1.0)
    assert after_hold.speed == 0.0


def test_pending_yaw_latency_comp_reduces_overshoot() -> None:
    car_cfg = CarModelConfig(latency_s=0.18, max_speed_mps=0.55)
    no_comp = AdaptivePidController(ControlConfig(delay_comp=0.0, max_wheel_step=50.0), car_cfg)
    with_comp = AdaptivePidController(ControlConfig(delay_comp=1.0, max_wheel_step=50.0), car_cfg)
    for i in range(6):
        obs = LaneObservation(TrackingState.TRACKING, lateral_error=0.4, preview_heading=0.2)
        c0 = no_comp.compute(obs, i * 0.04)
        c1 = with_comp.compute(obs, i * 0.04)
    # Pending positive yaw should pull steering back toward center to avoid overshoot.
    assert c1.wheel < c0.wheel


def test_safety_supervisor_stale_frame_and_estop() -> None:
    cfg = ApexConfig.from_json(Path("configs/apex_v2.json")).safety
    sup = SafetySupervisor(cfg)
    lane = LaneObservation(TrackingState.TRACKING, confidence=0.8)
    cmd = DriveCommand(wheel=60.0, speed=45.0)

    safe, status = sup.filter_command(cmd, lane, frame_ts=1.0, now_ts=1.05)
    assert not status.tripped
    assert math.isclose(safe.speed, 45.0)

    stale, status = sup.filter_command(cmd, lane, frame_ts=1.0, now_ts=1.5)
    assert status.tripped and status.reason == "stale_frame"
    assert stale == DriveCommand.stop()

    sup.trigger_estop("test")
    stopped, status = sup.filter_command(cmd, lane, frame_ts=2.0, now_ts=2.01)
    assert status.estop_latched and stopped == DriveCommand.stop()

    sup.rearm()
    safe2, status2 = sup.filter_command(cmd, lane, frame_ts=2.0, now_ts=2.01)
    assert not status2.tripped and math.isclose(safe2.speed, 45.0)


def test_closed_loop_local_sim_smoke() -> None:
    cfg = ApexConfig.from_json(Path("configs/apex_v2.json"))
    backend = LocalSimBackend("practice", duration_s=2.0)
    pipe = DrivingPipeline(cfg)
    with backend:
        metrics = pipe.run(backend)
    assert metrics.total_frames >= 25
    assert metrics.tracking_pct > 80.0


def test_rc_packet_encoding_checksum_and_neutral() -> None:
    from src.hardware.rc_backend import encode_control_packet

    car = CarModelConfig(stop_byte=128, min_throttle_byte=138, max_throttle_byte=175, steer_center_byte=128)
    raw, steer, throttle = encode_control_packet(50.0, 0.0, car)
    assert len(raw) == 16
    assert steer == 128 and throttle == 128
    assert raw[14] == (raw[9] ^ raw[10] ^ raw[11])

    raw2, steer2, throttle2 = encode_control_packet(75.0, 50.0, car)
    assert steer2 > 128 and 138 < throttle2 < 175
    assert raw2[14] == (raw2[9] ^ raw2[10] ^ raw2[11])


def test_right_turn_ignores_single_opposite_side_clutter_blob() -> None:
    """Regression test for CW real-car snap: single left blob must not flip an active right turn."""
    cam = CameraConfig(horizon_ratio=0.50, focal_ratio=0.532)
    vis = VisionConfig()
    tracker = ContrastLaneTracker(vis, cam)

    # Establish right-curving lock on a pink poster board.
    pink_bg = (120, 93, 171)
    ink = (25, 22, 25)
    for i in range(8):
        frame = _synthetic_road(pink_bg, ink, dash_shift_px=45.0, curve_px=95.0, borders=True)
        obs = tracker.detect(FramePacket(i * 0.04, i, frame))
    assert obs.state == TrackingState.TRACKING
    assert obs.lateral_error > 0.10

    # Inject a stray single dark blob near the far-left edge while right dashes remain shifted right.
    cluttered = _synthetic_road(pink_bg, ink, dash_shift_px=65.0, curve_px=110.0, borders=False)
    cv2.rectangle(cluttered, (28, 290), (42, 304), ink, -1)
    obs2 = tracker.detect(FramePacket(8 * 0.04, 8, cluttered))
    assert obs2.lateral_error > 0.0


def test_chromatic_board_stops_when_leaving_onto_neutral_floor() -> None:
    """Regression test for CCW off-board excursion: neutral gray floor grout lines must not be tracked."""
    cam = CameraConfig(horizon_ratio=0.50, focal_ratio=0.532)
    vis = VisionConfig(max_hold_frames=3)
    tracker = ContrastLaneTracker(vis, cam)

    pink_bg = (130, 98, 178)
    ink = (24, 20, 24)
    for i in range(10):
        obs = tracker.detect(FramePacket(i * 0.04, i, _synthetic_road(pink_bg, ink)))
    assert obs.state == TrackingState.TRACKING

    # Simulate gray tile floor with a dark grout line right down the center.
    floor = _synthetic_road((140, 142, 144), (55, 55, 55), borders=True)
    for j in range(10, 16):
        obs_floor = tracker.detect(FramePacket(j * 0.04, j, floor))
    assert obs_floor.state == TrackingState.LOST
    assert obs_floor.confidence == 0.0


def test_controller_prioritizes_lane_recovery_over_opposing_heading() -> None:
    """When far off-center (err=+0.95), an opposing heading (-1.0) must not steer away from the lane."""
    ctl = AdaptivePidController(ControlConfig(delay_comp=0.0), CarModelConfig(latency_s=0.0))
    obs = LaneObservation(
        state=TrackingState.TRACKING,
        lateral_error=0.95,
        preview_heading=-1.0,
        confidence=0.5,
    )
    cmd = ctl.compute(obs, 0.0)
    assert cmd.wheel > 65.0


def test_single_outer_border_guides_through_hairpin_and_expires_safely() -> None:
    """Bounded single-border inward offset guides through YUV420p hairpins and expires after limit."""
    from src.simulation.backends import _simulate_rtsp_yuv420_and_glare

    cam = CameraConfig(horizon_ratio=0.50, focal_ratio=0.532)
    vis = VisionConfig(
        polarity_mode="dark_on_light",
        single_border_fallback=True,
        max_rail_only_frames=4,
        max_hold_frames=2,
    )
    tracker = ContrastLaneTracker(vis, cam)

    pink_bg = (145, 92, 208)
    ink = (22, 18, 22)
    for i in range(5):
        lead = _simulate_rtsp_yuv420_and_glare(
            _synthetic_road(pink_bg, ink, dash_shift_px=40.0, curve_px=95.0, borders=True),
            glare=True,
        )
        tracker.detect(FramePacket(i * 0.04, i, lead))

    # Inside a 180-deg right hairpin, dashes temporarily exit the FOV and only a thin
    # horizontal/diagonal black outer border remains across the pink board.
    hairpin = np.full((360, 640, 3), pink_bg, dtype=np.uint8)
    hairpin[:175, :] = (130, 130, 130)
    border_pts = np.array([[70, 330], [210, 275], [390, 245], [560, 236]], dtype=np.int32)
    cv2.polylines(hairpin, [border_pts], False, ink, 4, cv2.LINE_AA)
    hairpin_rtsp = _simulate_rtsp_yuv420_and_glare(hairpin, glare=True)

    obs = tracker.detect(FramePacket(5 * 0.04, 5, hairpin_rtsp))
    assert obs.state == TrackingState.TRACKING
    assert obs.note == "single_border_offset"
    assert obs.lateral_error > 0.10

    # Once max_rail_only_frames + max_hold_frames are exhausted without new dashes, it expires to LOST.
    for i in range(6, 6 + vis.max_rail_only_frames + vis.max_hold_frames + 1):
        obs = tracker.detect(FramePacket(i * 0.04, i, hairpin_rtsp))
    assert obs.state == TrackingState.LOST
    assert obs.confidence == 0.0


def test_sbend_left_anticipation_and_throttle_debounce_prevent_surge() -> None:
    """Wide entry into a left C/S-bend anticipates far left curvature without surging throttle."""
    ctl_cfg = ControlConfig(min_speed=42.0, max_speed=84.0, speed_deadband=0.08)
    ctl = AdaptivePidController(ctl_cfg, CarModelConfig())

    # Active left cornering followed by a 2-frame (0.08s) straight dropout must stay at cornering byte tier.
    in_turn = LaneObservation(
        TrackingState.TRACKING,
        lateral_error=0.15,
        preview_heading=-0.70,
        preview_turn=0.70,
        confidence=0.85,
    )
    cmd_turn = ctl.compute(in_turn, 0.00)
    assert cmd_turn.wheel < 25.0
    assert cmd_turn.speed <= 45.0

    brief_flat = LaneObservation(
        TrackingState.TRACKING,
        lateral_error=-0.01,
        preview_heading=0.01,
        preview_turn=0.01,
        confidence=0.70,
    )
    cmd_blink_1 = ctl.compute(brief_flat, 0.04)
    cmd_blink_2 = ctl.compute(brief_flat, 0.08)
    assert cmd_blink_1.speed <= 56.0
    assert cmd_blink_2.speed <= 56.0

    # Sustained straightaway (>= 0.16s) opens full configured straightaway speed.
    ctl.compute(brief_flat, 0.12)
    cmd_straight = ctl.compute(brief_flat, 0.16)
    assert cmd_straight.speed > 78.0


def test_understeer_governor_slows_saturated_left_lock_only() -> None:
    """Saturated left lock with large outside error slows the car; right lock is unaffected."""
    cfg = ControlConfig(min_speed=58.0, max_speed=100.0, long_turn_speed=58.0, understeer_speed=44.0)
    left = LaneObservation(
        TrackingState.TRACKING, lateral_error=-0.95, preview_heading=-0.6, preview_turn=0.6, confidence=0.9
    )
    right = LaneObservation(
        TrackingState.TRACKING, lateral_error=0.95, preview_heading=0.6, preview_turn=0.6, confidence=0.9
    )
    ctl_l = AdaptivePidController(cfg, CarModelConfig())
    ctl_r = AdaptivePidController(cfg, CarModelConfig())
    cmd_l = ctl_l.compute(left, 0.0)
    cmd_r = ctl_r.compute(right, 0.0)
    assert cmd_l.wheel < 5.0 and cmd_l.speed <= 44.0
    assert cmd_r.wheel > 95.0 and cmd_r.speed >= 58.0


def test_sigma_delta_throttle_delivers_exact_fractional_duty_cycle() -> None:
    """Fractional throttle demand maps smoothly between integer UDP bytes and resets on stop."""
    from src.hardware.rc_backend import _SigmaDeltaThrottle

    car = CarModelConfig(min_throttle_byte=145, max_throttle_byte=148, stop_byte=128)
    mod = _SigmaDeltaThrottle(car)
    # 50% of [145, 148] = 146.50 -> alternates 146 and 147 equally.
    samples = [mod.next_byte(50.0) for _ in range(20)]
    assert samples.count(146) == 10
    assert samples.count(147) == 10

    # Stop immediately returns stop_byte and clears accumulator.
    assert mod.next_byte(0.0) == 128
    # 42% of [145, 148] = 146.26 -> ~26% byte 147, ~74% byte 146.
    hairpin = [mod.next_byte(42.0) for _ in range(100)]
    assert 24 <= hairpin.count(147) <= 28
    assert 72 <= hairpin.count(146) <= 76





def test_real_car_straight_ignores_distant_sideways_dashes() -> None:
    cfg = ApexConfig.from_json("configs/apex_v2_real_car.json")
    tracker = ContrastLaneTracker(cfg.vision, cfg.camera)
    frame = np.full((360, 640, 3), (120, 93, 171), np.uint8)
    # Near dashes are centered. Further around the bend the trail doubles back in depth.
    for x, y in [(320, 296), (320, 256), (320, 236), (372, 224), (526, 230)]:
        cv2.rectangle(frame, (x - 4, y - 6), (x + 4, y + 6), (25, 22, 25), -1)
    obs = tracker.detect(FramePacket(0.0, 0, frame))
    assert obs.dash_count >= 4
    assert abs(obs.preview_heading) < 0.1


def test_close_transverse_dash_is_not_a_solid_border() -> None:
    cam = CameraConfig(horizon_ratio=0.5, focal_ratio=0.532)
    vis = VisionConfig(work_width=360, roi_top=0.56, roi_bottom=0.98,
                       dash_length_m=0.052, dash_preview_m=0.18)
    frame = np.full((202, 360, 3), (120, 93, 171), np.uint8)
    for x, y, width in [(170, 181, 62), (232, 165, 40), (270, 151, 24)]:
        cv2.rectangle(frame, (x-width//2, y-2), (x+width//2, y+2), (25, 22, 25), -1)
    obs = ContrastLaneTracker(vis, cam).detect(FramePacket(0, 0, frame))
    assert obs.dash_count == 3
    assert obs.preview_heading > 0.2

    # A continuous boundary across the view must not become a center dash.
    frame[:] = (120, 93, 171)
    cv2.line(frame, (0, 175), (359, 175), (25, 22, 25), 4)
    obs = ContrastLaneTracker(vis, cam).detect(FramePacket(0, 0, frame))
    assert obs.dash_count == 0


def test_half_lane_is_not_a_pair_of_borders() -> None:
    cam = CameraConfig(horizon_ratio=0.5)
    vis = VisionConfig(work_width=360, roi_top=0.56, roi_bottom=0.98,
                       paired_min_width_m=0.11, single_border_fallback=False)
    for gap, expected in [(0.08, False), (0.16, True)]:
        frame = np.full((202, 360, 3), (120, 93, 171), np.uint8)
        for sign in (-1, 1):
            def point(y):
                return (round(180 + sign * gap * (y - 101) / 0.096), y)
            cv2.line(frame, point(115), point(200), (20, 20, 20), 4)
        obs = ContrastLaneTracker(vis, cam).detect(FramePacket(0, 0, frame))
        assert (obs.note == "paired_rails") == expected
