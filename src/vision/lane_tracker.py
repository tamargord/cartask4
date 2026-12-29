"""Connected-component and perspective-corridor lane detector for APEX v2.

Extracts center dashes and solid lane borders within the forward road region,
adapts local contrast thresholds under camera auto-exposure backlight, gates
chromatic poster-board surfaces in CIE-LAB space, and estimates lookahead lateral
error and heading from:
  1. Chained center-dash trails (`image_dash_chain`),
  2. Paired left/right border midpoints (`paired_rails`), or
  3. Bounded inward normal offset from a single visible outer border inside
     tight 180-degree hairpins (`single_border_offset`).
"""

from __future__ import annotations

from dataclasses import replace
import math

import cv2
import numpy as np

from src.core import (
    CameraConfig,
    FramePacket,
    LaneObservation,
    SurfacePolarity,
    TrackingState,
    VisionConfig,
)

_BOARD_CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
_BOARD_DILATE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
_STROKE_H_KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (17, 3))
_STROKE_V_KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 15))
_MASK_CLOSE_KERNEL = np.ones((3, 3), dtype=np.uint8)
_HALF_LANE_M = 0.075


class ContrastLaneTracker:
    """Real-time camera-only lane tracker operating strictly on BGR frames."""

    def __init__(self, vision_cfg: VisionConfig, camera_cfg: CameraConfig) -> None:
        self.cfg = vision_cfg
        self.camera = camera_cfg
        self.reset()

    def reset(self) -> None:
        self.previous: LaneObservation | None = None
        self.misses = 0
        self.single_rail_frames = 0
        self.jump_cand: float | None = None
        self.jump_count = 0
        self.surface: np.ndarray | None = None
        self.surface_confirmed = 0
        self.last_time: float | None = None

    @staticmethod
    def _crosses_rail(rail_mask: np.ndarray, x0: float, y0: float, x1: float, y1: float) -> bool:
        h_m, w_m = rail_mask.shape[:2]
        steps = int(max(abs(x1 - x0), abs(y1 - y0))) + 1
        if steps <= 2:
            return False
        t = np.linspace(0.08, 0.92, steps)
        xs = np.clip(np.rint(x0 + t * (x1 - x0)).astype(np.intp), 0, w_m - 1)
        ys = np.clip(np.rint(y0 + t * (y1 - y0)).astype(np.intp), 0, h_m - 1)
        return bool(np.any(rail_mask[ys, xs] > 0))

    def _miss(self, note: str) -> LaneObservation:
        self.misses += 1
        if self.previous is not None and self.misses <= self.cfg.max_hold_frames:
            return replace(
                self.previous,
                state=TrackingState.HOLDING,
                confidence=self.previous.confidence * (self.cfg.hold_decay ** self.misses),
                center_pixels=(),
                target_pixel=None,
                dash_count=0,
                note=note,
            )
        self.previous = None
        return LaneObservation(TrackingState.LOST, note=note)

    def _project_to_ground(
        self, u_px: np.ndarray, row_roi: np.ndarray, lo: int, sw: int, sh: int
    ) -> tuple[np.ndarray, np.ndarray]:
        y_world = row_roi + lo
        drop = np.maximum(2.0, y_world - self.camera.horizon_ratio * sh)
        z = 0.048 * self.camera.focal_ratio * sw / drop
        x = 0.048 * (u_px - sw * 0.5) / drop
        return x, z

    def _ground_to_roi(
        self, x_m: np.ndarray, z_m: np.ndarray, lo: int, sw: int, sh: int
    ) -> tuple[np.ndarray, np.ndarray]:
        z_safe = np.maximum(z_m, 0.03)
        drop = 0.048 * self.camera.focal_ratio * sw / z_safe
        y_roi = self.camera.horizon_ratio * sh + drop - lo
        u_px = sw * 0.5 + (x_m * drop) / 0.048
        return u_px, y_roi

    def _single_rail_offset(
        self,
        rails: list[tuple[float, float, np.ndarray, np.ndarray]],
        lo: int,
        sw: int,
        sh: int,
        rh: int,
    ) -> np.ndarray | None:
        if (
            not self.cfg.single_border_fallback
            or self.previous is None
            or not rails
            or self.single_rail_frames >= self.cfg.max_rail_only_frames
        ):
            return None

        _, _, xx, yy = max(rails, key=lambda r: len(r[2]))
        if len(xx) < 16:
            return None

        y_min, y_max = float(np.min(yy)), float(np.max(yy))
        if (y_max - y_min) < 8.0 and (float(np.max(xx)) - float(np.min(xx))) < sw * 0.16:
            return None

        sample_u: list[float] = []
        sample_v: list[float] = []
        if (y_max - y_min) >= (float(np.max(xx)) - float(np.min(xx))) * 0.55:
            for row in np.linspace(y_max, y_min, 9):
                hits = xx[np.abs(yy - row) <= 2.5]
                if len(hits):
                    sample_u.append(float(np.median(hits)))
                    sample_v.append(float(row))
        else:
            x_min, x_max = float(np.min(xx)), float(np.max(xx))
            for col in np.linspace(x_min, x_max, 9):
                hits = yy[np.abs(xx - col) <= 3.0]
                if len(hits):
                    sample_u.append(float(col))
                    sample_v.append(float(np.median(hits)))

        if len(sample_u) < 4:
            return None

        rx, rz = self._project_to_ground(
            np.asarray(sample_u, dtype=float),
            np.asarray(sample_v, dtype=float),
            lo,
            sw,
            sh,
        )
        if math.hypot(float(rx[-1]), float(rz[-1])) < math.hypot(float(rx[0]), float(rz[0])):
            rx, rz = rx[::-1], rz[::-1]

        dx = np.gradient(rx)
        dz = np.gradient(rz)
        norm = np.maximum(np.hypot(dx, dz), 1e-6)
        nx, nz = -dz / norm, dx / norm

        prev_err = self.previous.lateral_error
        if abs(prev_err) > 0.22:
            want_sign = 1.0 if prev_err > 0.0 else -1.0
            med_nx = float(np.median(nx))
            if abs(med_nx) > 0.12:
                side = 1.0 if (med_nx * want_sign >= 0.0) else -1.0
            else:
                dot_cam = float(np.median(-(nx * rx + nz * rz)))
                side = 1.0 if dot_cam >= 0.0 else -1.0
        else:
            dot_cam = float(np.median(-(nx * rx + nz * rz)))
            side = 1.0 if dot_cam >= 0.0 else -1.0

        cx = rx + side * _HALF_LANE_M * nx
        cz = np.maximum(0.04, rz + side * _HALF_LANE_M * nz)
        cu, cv = self._ground_to_roi(cx, cz, lo, sw, sh)

        cand_err = float(cx[-1] / 0.075)
        if abs(prev_err) > 0.42 and cand_err * prev_err < -0.05:
            return None

        pts = np.column_stack([np.clip(cu, 0.0, sw - 1.0), np.clip(cv, 0.0, rh - 1.0)])
        return pts if len(pts) >= 3 else None

    def detect(self, packet: FramePacket) -> LaneObservation:
        frame = packet.image
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3 or min(frame.shape[:2]) < 32:
            return self._miss("invalid_image")

        h, w = frame.shape[:2]
        sw = self.cfg.work_width
        sh = round(sw * h / w)
        img = cv2.resize(frame, (sw, sh), interpolation=cv2.INTER_AREA)
        lo = max(0, round(sh * self.cfg.roi_top))
        hi = min(sh, round(sh * self.cfg.roi_bottom))
        if hi - lo < 10:
            return self._miss("invalid_roi")

        road = img[lo:hi]
        rh = road.shape[0]
        gray = cv2.cvtColor(road, cv2.COLOR_BGR2GRAY)

        lab = cv2.cvtColor(road, cv2.COLOR_BGR2LAB).astype(np.float32)
        patch = lab[round(0.60 * rh) :, round(0.25 * sw) : round(0.75 * sw), 1:].reshape(-1, 2)
        color = np.median(patch, axis=0)

        board_gate_mask: np.ndarray | None = None
        if self.cfg.road_color_gate and self.surface is not None and self.surface_confirmed >= 2:
            surf_chroma = float(np.linalg.norm(self.surface - np.array([128.0, 128.0])))
            if surf_chroma > 13.5:
                ab_dist = np.hypot(lab[:, :, 1] - float(self.surface[0]), lab[:, :, 2] - float(self.surface[1]))
                tol = max(14.5, min(25.0, self.cfg.road_color_tolerance * 0.42))
                raw_board = ((ab_dist <= tol).astype(np.uint8)) * 255
                closed_board = cv2.morphologyEx(raw_board, cv2.MORPH_CLOSE, _BOARD_CLOSE_KERNEL)
                if cv2.countNonZero(closed_board) < 0.04 * (rh * sw):
                    return self._miss("surface_changed")
                board_gate_mask = cv2.dilate(closed_board, _BOARD_DILATE_KERNEL)

        if board_gate_mask is not None and cv2.countNonZero(board_gate_mask) >= 40:
            background = float(np.median(gray[board_gate_mask > 0]))
        else:
            background = float(np.median(gray))

        mode = self.cfg.polarity_mode
        light_ink = mode == "light_on_dark" or (mode == "auto" and background < 90.0)
        pol = SurfacePolarity.LIGHT_ON_DARK if light_ink else SurfacePolarity.DARK_ON_LIGHT

        backlight_scale = 1.0
        if not light_ink and background < 108.0:
            backlight_scale = max(0.55, background / 108.0)

        smooth = cv2.GaussianBlur(gray, (3, 3), 0)
        if light_ink:
            c_h = cv2.morphologyEx(smooth, cv2.MORPH_TOPHAT, _STROKE_H_KERNEL)
            c_v = cv2.morphologyEx(smooth, cv2.MORPH_TOPHAT, _STROKE_V_KERNEL)
        else:
            c_h = cv2.morphologyEx(smooth, cv2.MORPH_BLACKHAT, _STROKE_H_KERNEL)
            c_v = cv2.morphologyEx(smooth, cv2.MORPH_BLACKHAT, _STROKE_V_KERNEL)
        contrast = cv2.max(c_h, c_v)
        diff = (gray.astype(float) - background) if light_ink else (background - gray.astype(float))

        diff_thr = max(9.0, max(15.0, self.cfg.contrast_threshold * 0.70) * backlight_scale)
        cont_thr = max(6.5, max(11.0, self.cfg.contrast_threshold * 0.50) * backlight_scale)
        mask = ((diff > diff_thr) & (contrast > cont_thr)).astype(np.uint8)
        if board_gate_mask is not None:
            mask &= (board_gate_mask > 0).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _MASK_CLOSE_KERNEL)

        row_fill = np.mean(mask, axis=1)
        if np.any(row_fill > 0.82):
            mask[row_fill > 0.82, :] = 0

        n, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
        dashes: list[tuple[float, float, int]] = []
        rails: list[tuple[float, float, np.ndarray, np.ndarray]] = []
        rail_mask = np.zeros((rh, sw), dtype=np.uint8)
        for i in range(1, n):
            _, _, bw, bh, area = map(int, stats[i])
            if area < max(3, int(self.cfg.min_blob_area * 0.42)):
                continue
            cx, cy = map(float, centers[i])
            # A transverse dash can look like a solid line in a tight bend.
            # Its physical length stays short even when it spans many pixels.
            if self.cfg.dash_length_m > 0 and bw >= 2 * bh and cy >= rh * 0.30:
                drop = max(2.0, lo + cy - self.camera.horizon_ratio * sh)
                width_m = 0.048 * bw / drop
                if 0.012 <= width_m <= self.cfg.dash_length_m and area >= 0.12 * bw * bh:
                    dashes.append((cx, cy, area))
                    continue
            # A lengthwise dash immediately under the camera is often taller
            # than the distant rails. Keep it if it fits the dash profile.
            vertical_dash = (self.cfg.ground_pursuit and cy > 0.42 * rh
                             and bh > bw and bh <= rh * self.cfg.max_dash_height_ratio)
            if not vertical_dash and (bw > sw * 0.14 or bh > rh * 0.36 or
                                      (max(bw, bh) > 5 * max(1, min(bw, bh)) and area > 16)):
                yy, xx = np.where(labels == i)
                if len(xx) > 10:
                    rails.append((cx, cy, xx, yy))
                    rail_mask[yy, xx] = 255
                continue
            if bw > sw * 0.16 or (not vertical_dash and bh > rh * 0.46) or area > self.cfg.max_blob_area or area < 0.14 * bw * bh:
                continue
            dashes.append((cx, cy, area))

        ref = sw * 0.5
        if self.previous is not None:
            ref += self.previous.lateral_error * sw * 0.25

        best: list[tuple[float, float, int]] = []
        best_score = -math.inf
        ray_x0 = float(np.clip(ref, sw * 0.22, sw * 0.78))
        # Measure gaps in the road plane. Pixel distances shrink near the horizon.
        ground = {}
        if self.cfg.ground_pursuit and dashes:
            gx, gz = self._project_to_ground(*np.asarray(dashes).T[:2], lo, sw, sh)
            ground = dict(zip(dashes, zip(gx.tolist(), gz.tolist())))
        for seed in dashes:
            if ground and ground[seed][1] > 0.29:
                continue
            if seed[1] < rh * (0.32 if self.cfg.dash_length_m > 0 else 0.20):
                continue
            if rails and self._crosses_rail(rail_mask, ray_x0, float(rh - 3), seed[0], seed[1]):
                continue
            trail = [seed]
            remain = [p for p in dashes if p != seed]
            while remain and len(trail) < 12:
                x0, y0, _ = trail[-1]
                if len(trail) > 1:
                    px0, py0, _ = trail[-2]
                    vx, vy = x0 - px0, y0 - py0
                else:
                    vx, vy = 0.0, -1.0
                candidates = []
                for p in remain:
                    dx, dy = p[0] - x0, p[1] - y0
                    dist = math.hypot(dx, dy)
                    if not (3.0 < dist < max(25.0, sw * 0.28)) or dy > rh * 0.08:
                        continue
                    if ground:
                        ax, az = ground[trail[-1]]
                        bx, bz = ground[p]
                        gap = math.hypot(bx - ax, bz - az)
                        if not 0.012 < gap < self.cfg.max_chain_gap_z * 0.048:
                            continue
                        if len(trail) > 1:
                            cx, cz = ground[trail[-2]]
                            align = ((ax-cx)*(bx-ax) + (az-cz)*(bz-az)) / (gap * math.hypot(ax-cx, az-cz))
                            if align < self.cfg.min_chain_align:
                                continue
                    if rails and self._crosses_rail(rail_mask, x0, y0, p[0], p[1]):
                        continue
                    agreement = (dx * vx + dy * vy) / max(1e-6, dist * math.hypot(vx, vy))
                    if agreement < -0.12:
                        continue
                    candidates.append((dist - 18.0 * agreement, p))
                if not candidates:
                    break
                _, chosen = min(candidates, key=lambda z: z[0])
                trail.append(chosen)
                remain.remove(chosen)
            score = 14.0 * len(trail) + 0.15 * seed[2] - 0.34 * abs(seed[0] - ref)
            # Prefer a nearby anchor over a long chain on the next leg of a bend.
            score += self.cfg.near_dash_weight * seed[1] / rh
            if score > best_score:
                best_score = score
                best = trail

        note = "image_dash_chain"
        pts: np.ndarray | None = None
        if len(best) >= 2:
            pts = np.array([(p[0], p[1]) for p in best], dtype=float)
            self.single_rail_frames = 0
        elif self.cfg.border_fallback and len(rails) >= 2:
            midpoints: list[tuple[float, float]] = []
            for row in np.linspace(rh * 0.88, rh * 0.28, 10):
                anchor = midpoints[-1][0] if midpoints else ref
                left_candidates: list[tuple[float, int]] = []
                right_candidates: list[tuple[float, int]] = []
                for idx_r, (_, _, xx, yy) in enumerate(rails):
                    vals = xx[np.abs(yy - row) <= 2]
                    if not len(vals):
                        continue
                    u_med = float(np.median(vals))
                    if u_med < anchor - sw * 0.05:
                        left_candidates.append((u_med, idx_r))
                    elif u_med > anchor + sw * 0.05:
                        right_candidates.append((u_med, idx_r))
                if not left_candidates or not right_candidates:
                    continue
                l_u, i_l = max(left_candidates, key=lambda c: c[0])
                r_u, i_r = min(right_candidates, key=lambda c: c[0])
                if i_l == i_r or not (sw * 0.22 < (r_u - l_u) < sw * 0.94):
                    continue
                # A dash and one edge are only half a lane apart. Treating them
                # as a pair can reverse steering midway through a hairpin.
                drop = max(2.0, row + lo - self.camera.horizon_ratio * sh)
                if 0.048 * (r_u - l_u) / drop < self.cfg.paired_min_width_m:
                    continue
                mid = (l_u + r_u) * 0.5
                if abs(mid - anchor) > sw * 0.18:
                    continue
                midpoints.append((mid, float(row)))
            if len(midpoints) >= 3:
                pts = np.asarray(midpoints, dtype=float)
                note = "paired_rails"
                self.single_rail_frames = 0

        if pts is None:
            single_pts = self._single_rail_offset(rails, lo, sw, sh, rh)
            if single_pts is not None:
                pts = single_pts
                note = "single_border_offset"
                self.single_rail_frames += 1
            else:
                return self._miss("insufficient_dash_evidence")

        x, z = self._project_to_ground(pts[:, 0], pts[:, 1], lo, sw, sh)
        far_chain_hdg = 0.0
        if note == "single_border_offset":
            near_i, far_i = 0, len(z) - 1
            near_x = float(pts[near_i, 0])
        elif note == "image_dash_chain" and self.cfg.dash_preview_m > 0:
            # Preserve trail order through hairpins. Sorting by depth can select
            # the returning leg or a distant fragment at the same depth.
            arc = np.cumsum(np.hypot(np.diff(x), np.diff(z)))
            distances = np.r_[0.0, arc]
            preview = self.cfg.dash_preview_m
            # Three aligned near marks followed by a depth reversal usually
            # indicate the return lane. Keep its heading out of the controller.
            if len(z) >= 5 and np.ptp(x[:3]) < 0.012 and np.any(np.diff(z[2:]) < 0):
                preview = min(preview, float(arc[1]))
            if self.cfg.ground_pursuit:
                # Lookahead is measured from the car, not from the first visible dash.
                preview = max(0.0, preview - math.hypot(x[0], z[0]))
            samples = [0.0, preview, preview + self.cfg.dash_preview_m if self.cfg.ground_pursuit else 2 * preview]
            x = np.interp(samples, distances, x)
            z = np.interp(samples, distances, z)
            near_i, far_i = 0, 1
            near_x = float(pts[0, 0])
            far_chain_hdg = float(np.clip((x[2] - x[0]) / max(0.10, z[2] - z[0]), -1, 1))
        else:
            order = np.argsort(z)
            z = z[order]
            x = x[order]
            near_z_target = 0.065 + 0.035 * max(0.0, min(1.0, self.cfg.lookahead_ratio))
            far_z_target = near_z_target + 0.085
            near_i = int(np.argmin(np.abs(z - near_z_target)))
            far_i = int(np.argmin(np.abs(z - far_z_target)))
            if len(z) >= 2 and far_i <= near_i:
                near_i = max(0, min(near_i, len(z) - 2))
                far_i = len(z) - 1
            near_x = float(pts[order[near_i], 0])
            if len(z) >= 4:
                chain_i = int(np.argmin(np.abs(z - 0.28)))
                if chain_i > near_i:
                    dz_c = max(0.08, float(z[chain_i] - z[near_i]))
                    far_chain_hdg = float(np.clip((x[chain_i] - x[near_i]) / max(0.10, dz_c), -1.0, 1.0))

        aim_i = far_i if note == "single_border_offset" else near_i
        raw_err = float(np.clip(x[aim_i] / 0.075, -1.0, 1.0))
        extreme_flip = (
            self.previous is not None
            and raw_err * self.previous.lateral_error < -0.15
            and abs(raw_err - self.previous.lateral_error) > 1.25
        )
        untrusted_jump = note != "image_dash_chain" or len(best) < 3 or extreme_flip
        if (
            untrusted_jump
            and self.previous is not None
            and raw_err * self.previous.lateral_error < -0.05
            and abs(raw_err - self.previous.lateral_error) > max(0.55, self.cfg.max_error_jump * 1.8)
        ):
            if self.jump_cand is not None and abs(raw_err - self.jump_cand) <= 0.30:
                self.jump_count += 1
            else:
                self.jump_count = 1
            self.jump_cand = raw_err
            if self.jump_count < self.cfg.reacquire_frames:
                return self._miss("jump_rejected")
        self.jump_cand = None
        self.jump_count = 0
        err = raw_err
        dz_span = max(0.05, float(z[far_i] - z[near_i])) if far_i != near_i else 0.10
        mid_hdg = float(np.clip((x[far_i] - x[near_i]) / max(0.09, dz_span), -1.0, 1.0))
        if self.cfg.ground_pursuit and note == "image_dash_chain":
            mid_hdg = float(np.clip(math.atan2(x[1], z[1]) / (math.pi / 4), -1, 1))
            far_chain_hdg = float(np.clip(math.atan2(x[2], z[2]) / (math.pi / 4), -1, 1))
        # Left turns have a wider physical turning radius (R_min ~ 14.3 cm); when far dashes curve left
        # and the car is entering on the outside (err > 0), blend far-chain heading early to turn in cleanly.
        if far_chain_hdg < -0.25 and mid_hdg < 0.05:
            w_far = 0.72 if err > 0.02 else 0.15
            heading = min(mid_hdg, (1.0 - w_far) * mid_hdg + w_far * far_chain_hdg)
        else:
            heading = mid_hdg
        # Anticipate a bend only when near and far dashes agree on its direction.
        if (note == "image_dash_chain" and abs(err) < 0.4 and abs(mid_hdg) > 0.06
                and mid_hdg * far_chain_hdg > mid_hdg ** 2):
            mix = float(np.clip(self.cfg.bend_preview_mix, 0.0, 1.0))
            heading += mix * (far_chain_hdg - heading)
        upcoming_turn = max(abs(heading), abs(far_chain_hdg) * 0.85)

        edge_bias = 0.0
        clear_ahead_z = 7.0
        if rails:
            push_r = 0.0
            push_l = 0.0
            margin_m = max(0.040, 0.075 * self.cfg.border_clearance_x)
            for _, _, xx, yy in rails:
                step = max(1, len(xx) // 28)
                rx_i, rz_i = self._project_to_ground(
                    xx[::step].astype(float), yy[::step].astype(float), lo, sw, sh
                )
                ahead_mask = np.abs(rx_i) < 0.034
                if np.any(ahead_mask):
                    clear_ahead_z = min(clear_ahead_z, float(np.clip(np.min(rz_i[ahead_mask]) / 0.052, 0.5, 7.0)))
                near_anchor_x = float(rx_i[int(np.argmin(rz_i))])
                close_mask = rz_i < 0.22
                if not np.any(close_mask):
                    continue
                if near_anchor_x < 0.0:
                    push_r = max(push_r, max(0.0, 1.0 + float(np.max(rx_i[close_mask])) / margin_m))
                else:
                    push_l = max(push_l, max(0.0, 1.0 - float(np.min(rx_i[close_mask])) / margin_m))
            edge_bias = float(np.clip(push_r - push_l, -1.0, 1.0)) * self.cfg.max_edge_bias

        if self.previous is not None:
            a = min(1.0, max(0.0, self.cfg.ema_alpha))
            err = a * err + (1.0 - a) * self.previous.lateral_error
            heading = a * heading + (1.0 - a) * self.previous.preview_heading
            edge_bias = 0.5 * edge_bias + 0.5 * self.previous.edge_bias

        if self.cfg.ground_pursuit and self.previous is not None and self.last_time is not None:
            dt = max(0.005, min(0.15, packet.timestamp - self.last_time))
            bound = self.cfg.max_err_rate * dt
            if bound > 0:
                err = self.previous.lateral_error + float(np.clip(err - self.previous.lateral_error, -bound, bound))
                heading = self.previous.preview_heading + float(np.clip(heading - self.previous.preview_heading, -bound, bound))
        self.last_time = packet.timestamp
        if note == "image_dash_chain":
            new_chroma = float(np.linalg.norm(color - np.array([128.0, 128.0])))
            old_chroma = (
                float(np.linalg.norm(self.surface - np.array([128.0, 128.0])))
                if self.surface is not None
                else 0.0
            )
            if not (self.surface is not None and self.surface_confirmed >= 3 and old_chroma >= 16.0 and new_chroma < 10.5):
                self.surface = color if self.surface is None else self.surface * 0.90 + color * 0.10
                self.surface_confirmed = min(100, self.surface_confirmed + 1)

        self.misses = 0

        def to_full_px(u_val: float, v_val: float) -> tuple[int, int]:
            return (
                int(np.clip(round(u_val * w / sw), 0, w - 1)),
                int(np.clip(round((v_val + lo) * h / sh), 0, h - 1)),
            )

        center = tuple(to_full_px(float(px_u), float(px_v)) for px_u, px_v in pts)
        # Mark the actual heading sample, including interpolated previews.
        target_u, target_v = self._ground_to_roi(x[far_i], z[far_i], lo, sw, sh)
        target = to_full_px(float(target_u), float(target_v))
        left_px: list[tuple[int, int]] = []
        right_px: list[tuple[int, int]] = []
        for r_cx, _, xx, yy in rails:
            step = max(1, len(yy) // 18)
            ord_y = np.argsort(yy)[::step]
            target_side = left_px if r_cx < near_x else right_px
            target_side.extend(to_full_px(float(xx[k]), float(yy[k])) for k in ord_y)

        conf = (
            0.48
            if note == "single_border_offset"
            else (0.65 if note == "paired_rails" else min(0.95, 0.42 + 0.10 * len(best)))
        )
        obs = LaneObservation(
            TrackingState.TRACKING,
            lateral_error=err,
            preview_heading=heading,
            curvature=heading * 0.65,
            edge_bias=edge_bias,
            preview_turn=max(upcoming_turn, 1.0 if clear_ahead_z < 3.6 else 0.0),
            clear_ahead_z=clear_ahead_z,
            confidence=conf,
            polarity=pol,
            center_pixels=center,
            left_border_pixels=tuple(left_px),
            right_border_pixels=tuple(right_px),
            target_pixel=target,
            dash_count=len(best) if note == "image_dash_chain" else 0,
            note=note,
        )
        self.previous = obs
        return obs
