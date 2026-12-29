"""Physical Wi-Fi RC car backend implementing the unified CarBackend port.

Uses a low-latency background frame grabber (always keeping only the newest frame)
and sends 16-byte UDP control packets with XOR checksum, matching the course's
starter hardware protocol. Hardware-specific bytes come strictly from ApexConfig.
"""

from __future__ import annotations

import os
import socket
from threading import Event, Lock, Thread
from time import perf_counter, sleep

import cv2

from src.core import CarBackend, CarModelConfig, DriveCommand, FramePacket, SafetyConfig, VideoMeta

_BASE_PACKET = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")


def encode_control_packet(
    wheel: float,
    speed: float,
    car: CarModelConfig,
    *,
    throttle_byte_override: int | None = None,
) -> tuple[bytes, int, int]:
    """Convert normalized (wheel, speed) in [0, 100] to the 16-byte UDP packet."""
    w = max(0.0, min(100.0, float(wheel)))
    s = max(0.0, min(100.0, float(speed)))
    norm = (w - 50.0) / 50.0
    span = car.steer_left_span if norm < 0.0 else car.steer_right_span
    steer_byte = max(0, min(255, int(round(car.steer_center_byte + norm * span))))

    if throttle_byte_override is not None:
        throttle_byte = max(0, min(255, int(throttle_byte_override)))
    elif s <= 0.0:
        throttle_byte = car.stop_byte
    else:
        lo = car.min_throttle_byte
        hi = max(lo, car.max_throttle_byte)
        throttle_byte = max(0, min(255, int(round(lo + (s / 100.0) * (hi - lo)))))

    pkt = bytearray(_BASE_PACKET)
    pkt[9] = steer_byte
    pkt[10] = throttle_byte
    pkt[14] = pkt[9] ^ pkt[10] ^ pkt[11]
    return bytes(pkt), steer_byte, throttle_byte


class _SigmaDeltaThrottle:
    """First-order sigma-delta modulator for smooth fractional throttle bytes.

    Because the RC car's UDP protocol only accepts integer throttle bytes
    (e.g. 146 = slow hairpin, 147 = brisk cruise), plain rounding discards
    fractional control demand across most of the speed curve. Accumulating
    the fractional residual across camera frames (~24 Hz) produces a smooth
    duty cycle averaged by the motor's ~0.42s mechanical inertia.
    """

    def __init__(self, car: CarModelConfig) -> None:
        self._car = car
        self._accum = 0.0

    def reset(self) -> None:
        self._accum = 0.0

    def next_byte(self, speed_pct: float) -> int:
        s = max(0.0, min(100.0, float(speed_pct)))
        if s <= 0.0:
            self._accum = 0.0
            return self._car.stop_byte
        lo = self._car.min_throttle_byte
        hi = max(lo, self._car.max_throttle_byte)
        target = lo + (s / 100.0) * (hi - lo)
        base = int(target)
        frac = target - base
        self._accum += frac
        if self._accum >= 1.0:
            self._accum -= 1.0
            return min(hi, base + 1)
        return max(lo, min(hi, base))


class PhysicalCarBackend(CarBackend):
    """Low-latency RTSP + UDP backend for the course RC car (172.16.11.1)."""

    def __init__(self, car_cfg: CarModelConfig, safety_cfg: SafetyConfig, *, dry_run: bool = False) -> None:
        self._car = car_cfg
        self._safety = safety_cfg
        self._dry_run = bool(dry_run)
        self._sock: socket.socket | None = None
        self._stop_evt = Event()
        self._lock = Lock()
        self._latest: FramePacket | None = None
        self._last_delivered_idx = -1
        self._last_delivered_ts: float | None = None
        self._reader: Thread | None = None
        self._meta = VideoMeta(640, 360, 25.0, None)
        self._error: Exception | None = None
        self._throttle = _SigmaDeltaThrottle(car_cfg)

    def open(self) -> None:
        os.environ.setdefault(
            "OPENCV_FFMPEG_CAPTURE_OPTIONS",
            "rtsp_transport;udp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0",
        )
        cap = cv2.VideoCapture(self._car.rtsp_url, cv2.CAP_FFMPEG)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            raise ConnectionError(f"Could not open RC camera stream: {self._car.rtsp_url}")
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or 640
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or 360
        fps = float(cap.get(cv2.CAP_PROP_FPS))
        self._meta = VideoMeta(width=w, height=h, fps=fps if 1.0 <= fps <= 60.0 else 25.0, frame_count=None)

        if not self._dry_run:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.settimeout(self._safety.heartbeat_s)

        self._stop_evt.clear()
        self._error = None
        self._latest = None
        self._last_delivered_idx = -1
        self._last_delivered_ts = None
        self._throttle.reset()
        self._reader = Thread(target=self._grab_loop, args=(cap,), daemon=True)
        self._reader.start()

    def _grab_loop(self, cap: cv2.VideoCapture) -> None:
        idx = 0
        try:
            while not self._stop_evt.is_set():
                ok, frame = cap.read()
                if not ok:
                    self._error = RuntimeError("Camera stream ended unexpectedly")
                    break
                pkt = FramePacket(timestamp=perf_counter(), frame_idx=idx, image=frame)
                idx += 1
                with self._lock:
                    self._latest = pkt
        finally:
            cap.release()

    def read_frame(self) -> FramePacket | None:
        deadline = perf_counter() + self._safety.fault_timeout_s
        while not self._stop_evt.is_set():
            if self._error is not None:
                return None
            with self._lock:
                pkt = self._latest
            now = perf_counter()
            if self._last_delivered_ts is not None and now - self._last_delivered_ts >= self._safety.frame_timeout_s:
                # End the run rather than wait fault_timeout_s with previous motor command active.
                return None
            if pkt is not None and pkt.frame_idx != self._last_delivered_idx:
                if now - pkt.timestamp >= self._safety.frame_timeout_s:
                    return None
                self._last_delivered_idx = pkt.frame_idx
                self._last_delivered_ts = pkt.timestamp
                return pkt
            if perf_counter() >= deadline:
                return None
            sleep(0.004)
        return None

    def send_command(self, command: DriveCommand) -> None:
        if self._dry_run or self._sock is None:
            return
        safe = command.clamped()
        if self._last_delivered_ts is None or perf_counter() - self._last_delivered_ts >= self._safety.frame_timeout_s:
            self.emergency_stop()
            raise RuntimeError("Camera frame stale before motor dispatch")
        t_byte = self._throttle.next_byte(safe.speed)
        payload, _, _ = encode_control_packet(
            safe.wheel, safe.speed, self._car, throttle_byte_override=t_byte
        )
        self._sock.sendto(payload, (self._car.udp_ip, self._car.udp_port))

    def emergency_stop(self) -> None:
        self._throttle.reset()
        if self._dry_run or self._sock is None:
            return
        payload, _, _ = encode_control_packet(50.0, 0.0, self._car)
        for _ in range(self._safety.stop_burst_count):
            try:
                self._sock.sendto(payload, (self._car.udp_ip, self._car.udp_port))
            except OSError:
                pass
            sleep(self._safety.heartbeat_s)

    def metadata(self) -> VideoMeta:
        return self._meta

    def close(self) -> None:
        self._stop_evt.set()
        try:
            self.emergency_stop()
        finally:
            if self._reader is not None:
                self._reader.join(timeout=1.5)
                self._reader = None
            if self._sock is not None:
                self._sock.close()
                self._sock = None
