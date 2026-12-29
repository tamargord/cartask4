"""Lightweight HUD and lane overlay renderer (runs outside the control path)."""

from __future__ import annotations

import cv2
import numpy as np

from src.core import DriveCommand, LaneObservation, TrackingState


def render_overlay(
    frame: np.ndarray,
    lane: LaneObservation,
    command: DriveCommand,
    *,
    fps: float = 0.0,
    horizon_ratio: float = 0.48,
) -> np.ndarray:
    """Return an annotated copy of frame without mutating the input array."""
    out = frame.copy()
    h, w = out.shape[:2]

    # Subtle horizon line reference.
    hy = int(round(horizon_ratio * h))
    cv2.line(out, (0, hy), (w, hy), (120, 120, 120), 1, cv2.LINE_AA)

    # Border dots (blue = left, green = right).
    for px in lane.left_border_pixels:
        cv2.circle(out, px, 3, (255, 110, 40), -1)
    for px in lane.right_border_pixels:
        cv2.circle(out, px, 3, (40, 220, 80), -1)

    # Centerline chain in yellow.
    if len(lane.center_pixels) >= 2:
        pts = np.array(lane.center_pixels, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [pts], False, (0, 240, 255), 3, cv2.LINE_AA)
    for px in lane.center_pixels:
        cv2.circle(out, px, 4, (0, 200, 255), -1)

    # Lookahead target point in magenta.
    if lane.target_pixel is not None:
        cv2.circle(out, lane.target_pixel, 7, (235, 90, 245), 2, cv2.LINE_AA)

    # Top status bar.
    color = {
        TrackingState.TRACKING: (50, 220, 100),
        TrackingState.HOLDING: (0, 200, 255),
        TrackingState.LOST: (60, 70, 255),
    }[lane.state]
    cv2.rectangle(out, (8, 8), (w - 8, 56), (20, 24, 28), -1)
    label = (
        f"{lane.state.value.upper()}  conf={lane.confidence:.2f}  "
        f"wheel={command.wheel:5.1f}%  speed={command.speed:5.1f}%"
    )
    cv2.putText(out, label, (18, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 1, cv2.LINE_AA)
    sub = (
        f"err={lane.lateral_error:+.2f}  hdg={lane.preview_heading:+.2f}  "
        f"pol={lane.polarity.value}  fps={fps:4.1f}  {lane.note}"
    )
    cv2.putText(out, sub, (18, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (205, 212, 218), 1, cv2.LINE_AA)

    # Compact steering bar at bottom.
    bar_w = min(220, w // 3)
    x0 = (w - bar_w) // 2
    y0 = h - 18
    cv2.rectangle(out, (x0, y0), (x0 + bar_w, y0 + 8), (45, 50, 56), -1)
    mid_x = x0 + bar_w // 2
    cv2.line(out, (mid_x, y0 - 2), (mid_x, y0 + 10), (180, 180, 180), 1)
    knob_x = int(round(x0 + (command.wheel / 100.0) * bar_w))
    cv2.circle(out, (knob_x, y0 + 4), 6, color, -1, cv2.LINE_AA)
    return out
