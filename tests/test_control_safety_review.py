"""Regression coverage for signal loss and stale physical frames. No hardware."""
from time import perf_counter
from unittest.mock import Mock

import numpy as np
import pytest

from src.benchmark.command_audit import audit
from src.core import ApexConfig, DriveCommand, FramePacket, LaneObservation, TrackingState
from src.hardware.rc_backend import PhysicalCarBackend
from src.safety.supervisor import SafetySupervisor


def config():
    return ApexConfig.from_json("configs/apex_v2_real_car.json")


def test_real_config_stops_on_first_lost_frame():
    cfg = config()
    sup = SafetySupervisor(cfg.safety)
    cmd = DriveCommand(wheel=75, speed=25)
    safe, status = sup.filter_command(cmd, LaneObservation(TrackingState.LOST), 1)
    assert safe == DriveCommand.stop()
    assert status.tripped and status.reason == "lane_not_verified"
    safe, status = sup.filter_command(cmd, LaneObservation(TrackingState.TRACKING), 2)
    assert safe == DriveCommand.stop() and status.reason == "confirm_centerline"
    good = LaneObservation(TrackingState.TRACKING, dash_count=3, lateral_error=0.15)
    other_lane = LaneObservation(TrackingState.TRACKING, dash_count=4, lateral_error=-1.0)
    for ts, lane in enumerate([good, other_lane, good, good], start=3):
        assert sup.filter_command(cmd, lane, ts)[0] == DriveCommand.stop()
    safe, status = sup.filter_command(cmd, good, 7)
    assert safe == cmd and not status.tripped


def test_stale_stream_returns_without_fault_timeout():
    cfg = config()
    backend = PhysicalCarBackend(cfg.car_model, cfg.safety, dry_run=True)
    backend._last_delivered_ts = perf_counter() - 1
    assert backend.read_frame() is None


def test_stale_first_frame_rejected():
    cfg = config()
    backend = PhysicalCarBackend(cfg.car_model, cfg.safety, dry_run=True)
    backend._latest = FramePacket(perf_counter() - 1, 0, np.zeros((5, 5, 3), np.uint8))
    assert backend.read_frame() is None


def test_motor_dispatch_rejects_stale_frame():
    cfg = config()
    backend = PhysicalCarBackend(cfg.car_model, cfg.safety)
    backend._sock = Mock()
    backend._last_delivered_ts = perf_counter() - 1
    backend.emergency_stop = Mock()
    with pytest.raises(RuntimeError, match="stale"):
        backend.send_command(DriveCommand(60, 48))
    backend.emergency_stop.assert_called_once()
    backend._sock.sendto.assert_not_called()


def test_audit_counts_quantized_bytes(tmp_path):
    p = tmp_path / "sample.csv"
    p.write_text("wheel,speed,state\n50,25,lost\n0,28,tracking\n100,48,tracking\n50,0,lost\n")
    summary = audit(p, config())
    assert summary["motor_byte_counts"] == {128: 1, 146: 2, 148: 1}
    assert summary["lost_powered_frames"] == 1
    assert summary["steering_saturated_pct"] == 50


def test_live_camera_uses_single_decoder_thread_without_motor_access(monkeypatch):
    import cv2
    from src.hardware import rc_backend

    cfg = config()
    camera = Mock()
    camera.isOpened.return_value = True
    camera.get.return_value = 0
    camera.read.return_value = (False, None)
    capture = Mock(return_value=camera)
    monkeypatch.setattr(rc_backend.cv2, "VideoCapture", capture)
    with PhysicalCarBackend(cfg.car_model, cfg.safety, dry_run=True) as backend:
        assert backend._sock is None
    capture.assert_called_once_with(cfg.car_model.rtsp_url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, 1])
    camera.release.assert_called_once()
