"""Color-agnostic dashed-centerline and border-guard lane tracker (v2.2).

Combines the proven scanline + ground-plane dash/rail geometry from Autonomous-RC
with adaptive road-surface perimeter gating and turn-direction consistency guards:
1. Trapezoidal ROI + local gap-opening morphological contrast (prevents dashes
   from merging into false borders under perspective foreshortening).
2. Dual-kernel stroke extraction: wide horizontal kernel for compact center dashes
   plus tall vertical kernel for horizontal/oblique borders crossing hairpin apexes.
3. Dynamic road-surface color learning (CIE-LAB / chroma) and off-hue rejection:
   suppresses colored signs/stickers, eliminates poster-board outer perimeter
   step-edges against the room floor, and stops safely if the car leaves the board.
4. Broken-border piece filtering and rail-crossing ray checks so neither adjacent
   lanes nor faint border gaps can hijack centerline tracking.
5. Hybrid 8-band gated scanline tracking + SVD-oriented ground-plane dash chaining
   + normal-offset single-rail pure-pursuit fallback (protected against mid-turn
   side flips and bounded in duration so floor grout lines are never followed).
6. Outer-wall crossing early turn-in (with extra lead on left turns) and directional
   multi-frame jump confirmation with slew-rate-limited lateral error.
"""

from __future__ import annotations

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

_LUMA_BGR = np.array([0.114, 0.587, 0.299], dtype=np.float32)
_STROKE_KERNEL = np.ones((3, 21), dtype=np.uint8)
_GAP_KERNEL = np.ones((9, 9), dtype=np.uint8)
_ROAD_CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 13))
_ROAD_DILATE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

_NEAR_Z = 1.15
_FAR_Z = 6.0
_MAX_BORDER_Z = 5.2
_BRAKE_Z = 2.5
_EDGE_Z = 2.5
_CHAIN_MAX_Z = 7.0
_BAND_MAX_GAP_Z = 3.0
_JOIN_GAP_PX = 24
_PIECE_MAX_DY_PX = 5
_PATH_MATCH_Z = 0.55
_PATH_MAX_DASHES = 3
_PATH_MAX_AGE = 5
_PATH_MIN_ALIGN = 0.48
_DASH_MIN_HALF_Z = 0.12
_OFF_HUE_FRACTION = 0.25
_WALL_MIN_X = 0.10
_WALL_MIN_SLOPE = 0.15
_WALL_MIN_ERROR = 0.48
_NOMINAL_DT_S = 0.04
_MAX_DT_S = 0.25


def _clamp(val: float, lo: float, hi: float) -> float:
    return float(min(max(val, lo), hi))


def _map_labels(lut: np.ndarray, labels: np.ndarray) -> np.ndarray:
    if len(lut) > 256:
        return lut[labels]
    table = np.zeros(256, dtype=lut.dtype)
    table[: len(lut)] = lut
    return cv2.LUT(labels.astype(np.uint8), table)


def _find_band_spans(band_mask: np.ndarray, min_pixels: int = 2) -> list[float]:
    col_counts = np.count_nonzero(band_mask, axis=0)
    active = np.flatnonzero(col_counts >= min_pixels)
    if len(active) == 0:
        return []
    starts = np.concatenate([[0], np.flatnonzero(np.diff(active) > 1) + 1])
    weights = col_counts[active]
    centers = np.add.reduceat(active * weights, starts) / np.add.reduceat(weights, starts)
    return centers.tolist()


class _PolarityEstimator:
    """Determines whether markings are darker or lighter than the road surface."""

    def __init__(self, mode: str = "auto") -> None:
        self._mode = mode
        self.reset()

    def reset(self) -> None:
        if self._mode == SurfacePolarity.LIGHT_ON_DARK.value:
            self._polarity = SurfacePolarity.LIGHT_ON_DARK
            self._locked = True
        elif self._mode == SurfacePolarity.DARK_ON_LIGHT.value:
            self._polarity = SurfacePolarity.DARK_ON_LIGHT
            self._locked = True
        else:
            self._polarity = SurfacePolarity.DARK_ON_LIGHT
            self._locked = False
        self._initialized = self._locked
        self._trusted = self._locked
        self._belief = 0.0
        self._stable_frames = 0
        self._opposing_frames = 0
        self._untracked_frames = 0

    @property
    def polarity(self) -> SurfacePolarity:
        return self._polarity

    def update(self, gray_roi: np.ndarray, road_bgr: np.ndarray | None, *, tracking: bool) -> bool:
        """Update polarity belief; returns True if polarity flipped."""
        if self._locked:
            return False

        self._untracked_frames = 0 if tracking else self._untracked_frames + 1
        if self._untracked_frames >= 45:
            self._trusted = False
            self._stable_frames = 0

        if self._trusted and not tracking:
            return False

        if road_bgr is not None and self._trusted and tracking:
            road_luma = float(road_bgr @ _LUMA_BGR)
        else:
            h, w = gray_roi.shape
            patch = gray_roi[h // 2 :, int(0.30 * w) : int(0.70 * w)]
            road_luma = float(np.median(patch)) if patch.size else 128.0
        tol = max(20.0, 0.25 * road_luma)

        closed = cv2.morphologyEx(gray_roi, cv2.MORPH_CLOSE, _STROKE_KERNEL)
        opened = cv2.morphologyEx(gray_roi, cv2.MORPH_OPEN, _STROKE_KERNEL)
        dark_strokes = cv2.compare(cv2.absdiff(closed, gray_roi), 25, cv2.CMP_GT)
        light_strokes = cv2.compare(cv2.absdiff(opened, gray_roi), 25, cv2.CMP_GT)
        on_road_dark = cv2.inRange(closed, max(0.0, road_luma - tol), min(255.0, road_luma + tol))
        on_road_light = cv2.inRange(opened, max(0.0, road_luma - tol), min(255.0, road_luma + tol))
        dark_px = cv2.countNonZero(cv2.bitwise_and(dark_strokes, on_road_dark))
        light_px = cv2.countNonZero(cv2.bitwise_and(light_strokes, on_road_light))
        total = dark_px + light_px
        min_px = 16 if not self._initialized else 32
        if total < min_px:
            if not self._initialized and road_luma < 80.0 and light_px >= 8 and light_px > dark_px * 2:
                self._polarity = SurfacePolarity.LIGHT_ON_DARK
                self._belief = -0.6
                self._initialized = True
            return False

        score = (dark_px - light_px) / float(total)
        if not self._initialized:
            if abs(score) < 0.22:
                return False
            self._polarity = SurfacePolarity.DARK_ON_LIGHT if score > 0.0 else SurfacePolarity.LIGHT_ON_DARK
            self._belief = score
            self._initialized = True
            return False

        self._belief += 0.20 * (score - self._belief)
        suggested = SurfacePolarity.DARK_ON_LIGHT if score > 0.0 else SurfacePolarity.LIGHT_ON_DARK
        if suggested == self._polarity:
            self._opposing_frames = 0
            if tracking:
                self._stable_frames += 1
                if self._stable_frames >= 10:
                    self._trusted = True
            return False

        if abs(score) < 0.30:
            return False
        self._opposing_frames += 1
        flip_limit = 50 if self._trusted else 5
        if self._opposing_frames >= flip_limit:
            self._polarity = suggested
            self._trusted = False
            self._stable_frames = 0
            self._opposing_frames = 0
            self._belief = score
            return True
        return False


class ContrastLaneTracker:
    """Real-time contrast-based lane detector returning normalized cues."""

    def __init__(self, vision_cfg: VisionConfig, camera_cfg: CameraConfig) -> None:
        self._cfg = vision_cfg
        self._cam = camera_cfg
        self._polarity_est = _PolarityEstimator(vision_cfg.polarity_mode)
        k_w = max(3, int(vision_cfg.morph_width) | 1)
        self._morph_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k_w, 3))
        k_bh = max(5, int(vision_cfg.border_kernel_height) | 1)
        self._border_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, k_bh))
        self._trap_cache: tuple[tuple[int, int], np.ndarray, np.ndarray] | None = None
        self.reset()

    def reset(self) -> None:
        self._polarity_est.reset()
        self._smoothed_error = 0.0
        self._shown_error = 0.0
        self._smoothed_heading = 0.0
        self._smoothed_curv = 0.0
        self._smoothed_bias = 0.0
        self._smoothed_turn_in = 0.0
        self._smoothed_clear = 0.0
        self._smoothed_band_x: np.ndarray | None = None
        self._smoothed_poly: np.ndarray | None = None
        self._last_polyline: tuple[tuple[int, int], ...] = ()
        self._last_target: tuple[int, int] | None = None
        self._path_px: np.ndarray | None = None
        self._path_age = 0
        self._dashes_only = False
        self._last_time: float | None = None
        self._hold_count = self._cfg.max_hold_frames + 1
        self._rail_only_frames = 0
        self._has_lock = False
        self._has_init_err = False
        self._has_shown_err = False
        self._jump_cand_count = 0
        self._jump_cand_err: float | None = None
        self._road_bgr: np.ndarray | None = None
        self._road_confirm_frames = 0
        self._lane_half: float | None = None
        self._dash_centroids = np.empty((0, 2), dtype=np.float64)
        self._dash_ids = np.empty(0, dtype=np.int64)
        self._dash_columns = np.empty((0, 2), dtype=np.int64)
        self._dash_label_map: np.ndarray | None = None

    def _drop_lock(self) -> None:
        self._has_lock = False
        self._smoothed_band_x = None
        self._smoothed_poly = None
        self._last_polyline = ()
        self._last_target = None
        self._path_px = None
        self._jump_cand_count = 0
        self._jump_cand_err = None
        self._rail_only_frames = 0

    def _get_trapezoid_mask(self, roi_h: int, roi_w: int) -> tuple[np.ndarray, np.ndarray]:
        key = (roi_h, roi_w)
        if self._trap_cache is not None and self._trap_cache[0] == key:
            return self._trap_cache[1], self._trap_cache[2]
        top_half = int(round(roi_w * self._cfg.roi_top_width_ratio * 0.5))
        bot_half = int(round(roi_w * self._cfg.roi_bottom_width_ratio * 0.5))
        cx = roi_w // 2
        poly = np.array(
            [
                [max(0, cx - bot_half), roi_h - 1],
                [min(roi_w - 1, cx + bot_half), roi_h - 1],
                [min(roi_w - 1, cx + top_half), 0],
                [max(0, cx - top_half), 0],
            ],
            dtype=np.int32,
        )
        mask = np.zeros((roi_h, roi_w), dtype=np.uint8)
        cv2.fillConvexPoly(mask, poly, 255)
        row_active = np.maximum(np.count_nonzero(mask, axis=1), 1).astype(np.float32)
        self._trap_cache = (key, mask, row_active)
        return mask, row_active

    def _horizon_row(self, roi_h: int) -> float:
        span = max(self._cfg.roi_bottom - self._cfg.roi_top, 1e-3)
        return -(self._cfg.roi_top - self._cam.horizon_ratio) * roi_h / span

    def _to_ground(self, us: np.ndarray, vs: np.ndarray, roi_w: int, roi_h: int) -> tuple[np.ndarray, np.ndarray]:
        depth = np.maximum(np.asarray(vs, dtype=np.float64) - self._horizon_row(roi_h), 1.0)
        focal = self._cam.focal_ratio * roi_w
        return (np.asarray(us, dtype=np.float64) - roi_w * 0.5) / depth, focal / depth

    def _to_image(self, gx: np.ndarray, gz: np.ndarray, roi_w: int, roi_h: int) -> tuple[np.ndarray, np.ndarray]:
        focal = self._cam.focal_ratio * roi_w
        gz_safe = np.maximum(gz, 1e-3)
        return roi_w * 0.5 + focal * gx / gz_safe, self._horizon_row(roi_h) + focal / gz_safe

    def _open_gaps(self, contrast: np.ndarray) -> np.ndarray:
        share = self._cfg.gap_contrast_ratio
        if share <= 0.0:
            return contrast
        ink = cv2.convertScaleAbs(cv2.dilate(contrast, _GAP_KERNEL), alpha=share)
        return cv2.subtract(contrast, cv2.compare(contrast, ink, cv2.CMP_LT))

    def _off_hue_map(self, roi_bgr: np.ndarray, gray_raw: np.ndarray) -> np.ndarray | None:
        limit = self._cfg.max_chroma_residual
        if limit <= 0.0 or self._road_bgr is None:
            return None
        blue, green, red = cv2.split(roi_bgr)
        neutral = cv2.subtract(
            cv2.max(cv2.max(blue, green), red),
            cv2.min(cv2.min(blue, green), red),
        )
        luma = max(float(self._road_bgr @ _LUMA_BGR), 1.0)
        tinted = [
            cv2.addWeighted(ch, 1.0, gray_raw, -float(road) / luma, 0.0, dtype=cv2.CV_32F)
            for ch, road in zip((blue, green, red), self._road_bgr)
        ]
        spread_mult = cv2.subtract(
            cv2.max(cv2.max(tinted[0], tinted[1]), tinted[2]),
            cv2.min(cv2.min(tinted[0], tinted[1]), tinted[2]),
        )
        # On real RTSP H.264 YUV420p (4:2:0) streams, thin horizontal black lines over a
        # colored poster board inherit the board's additive Cb/Cr chroma rather than scaling
        # chroma down proportionally with luma. Accept either multiplicative or additive match.
        g_f = gray_raw.astype(np.float32)
        yuv_res = [
            (ch.astype(np.float32) - g_f) - float(road - luma)
            for ch, road in zip((blue, green, red), self._road_bgr)
        ]
        spread_yuv = np.maximum(np.maximum(yuv_res[0], yuv_res[1]), yuv_res[2]) - np.minimum(
            np.minimum(yuv_res[0], yuv_res[1]), yuv_res[2]
        )
        spread = np.minimum(spread_mult, spread_yuv)
        dark_ink = gray_raw < min(78.0, 0.68 * luma)
        return (spread > limit) & (neutral > limit) & (~dark_ink)

    @staticmethod
    def _off_hue_labels(off_hue: np.ndarray | None, labels: np.ndarray, areas: np.ndarray) -> np.ndarray:
        if off_hue is None or len(areas) <= 1:
            return np.zeros(len(areas), dtype=bool)
        votes = np.bincount(labels[off_hue], minlength=len(areas))
        flagged = votes > _OFF_HUE_FRACTION * areas
        flagged[0] = False
        return flagged

    def _compute_road_interior_mask(
        self, roi_bgr: np.ndarray, trap_mask: np.ndarray, active_total: float
    ) -> tuple[np.ndarray | None, bool]:
        """Build an eroded road-surface mask when driving on a chromatic poster board.

        On colored poster boards (e.g. pink board on gray/beige floor), chrominance in
        CIE-LAB cleanly separates the board surface from the surrounding floor while
        remaining invariant to lighting shadows. Closing bridges over dark painted markings
        inside the board, and erosion trims the board's outer cut edge so the step-edge
        against the floor never spawns false dashes or borders.
        """
        if not self._cfg.road_color_gate or self._road_bgr is None or self._road_confirm_frames < 2:
            return None, False

        ref_patch = np.array([[np.clip(np.rint(self._road_bgr), 0, 255).astype(np.uint8)]], dtype=np.uint8)
        ref_lab = cv2.cvtColor(ref_patch, cv2.COLOR_BGR2LAB)[0, 0].astype(np.float32)
        ref_chroma = math.hypot(float(ref_lab[1] - 128.0), float(ref_lab[2] - 128.0))

        # Only enforce strict surface-perimeter gating when the board has distinct chroma
        # (like the pink course boards); neutral white/gray boards rely on rail & scanline gates
        # because adjacent gray floor tiles can share near-identical LAB values.
        if ref_chroma < 14.0:
            return None, False

        lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        dl = (lab[:, :, 0] - ref_lab[0]) * 0.35
        da = (lab[:, :, 1] - ref_lab[1]) * 1.35
        db = (lab[:, :, 2] - ref_lab[2]) * 1.35
        dist = np.sqrt(dl * dl + da * da + db * db)

        tol = min(30.0, max(22.0, self._cfg.road_color_tolerance * 0.55))
        raw_road = ((dist <= tol).astype(np.uint8)) * 255
        closed = cv2.morphologyEx(raw_road, cv2.MORPH_CLOSE, _ROAD_CLOSE_KERNEL)
        on_trap = cv2.bitwise_and(closed, trap_mask)
        visible_px = cv2.countNonZero(on_trap)
        if active_total > 0.0 and (visible_px / active_total) < 0.04:
            # Car genuinely left the chromatic poster board onto the room floor -> stop safely!
            # (Perimeter hairpins near the paper edge retain ~12-20% board pixels in the ROI;
            # board_mask below still masks out 100% of floor grout lines outside the board.)
            return None, True

        # Preserve outer borders drawn right near the board's cut perimeter while excluding floor tiles.
        board_mask = cv2.dilate(closed, _ROAD_DILATE_KERNEL)
        return board_mask, False

    def _update_road_color(self, roi_bgr: np.ndarray, marking_mask: np.ndarray, *, tracked: bool) -> None:
        roi_h, roi_w = roi_bgr.shape[:2]
        if self._road_bgr is not None and not tracked:
            return
        rows = np.linspace(roi_h * 0.35, roi_h - 1, num=10).astype(int)
        horizon = self._horizon_row(roi_h)
        half = 0.6 * (self._lane_half or 1.0) * np.maximum(rows - horizon, 2.0)
        if tracked and self._smoothed_poly is not None:
            centers = np.polyval(self._smoothed_poly, rows)
        else:
            centers = np.full(len(rows), roi_w * 0.5)
            half = np.minimum(half, roi_w * 0.20)
        samples: list[np.ndarray] = []
        for y, cx, hw in zip(rows, centers, half):
            x1, x2 = int(max(0, cx - hw)), int(min(roi_w, cx + hw))
            if x2 - x1 >= 4:
                line = roi_bgr[y, x1:x2:2]
                samples.append(line[marking_mask[y, x1:x2:2] == 0])
        if not samples:
            return
        px = np.concatenate(samples)
        if len(px) < 40:
            return
        med = np.median(px, axis=0).astype(np.float64)
        if self._road_bgr is not None and self._road_confirm_frames >= 3:
            old_p = np.array([[np.clip(np.rint(self._road_bgr), 0, 255).astype(np.uint8)]], dtype=np.uint8)
            new_p = np.array([[np.clip(np.rint(med), 0, 255).astype(np.uint8)]], dtype=np.uint8)
            old_lab = cv2.cvtColor(old_p, cv2.COLOR_BGR2LAB)[0, 0].astype(np.float32)
            new_lab = cv2.cvtColor(new_p, cv2.COLOR_BGR2LAB)[0, 0].astype(np.float32)
            old_c = math.hypot(float(old_lab[1] - 128.0), float(old_lab[2] - 128.0))
            new_c = math.hypot(float(new_lab[1] - 128.0), float(new_lab[2] - 128.0))
            if old_c >= 18.0 and new_c < 11.0:
                return
        self._road_bgr = med if self._road_bgr is None else 0.15 * med + 0.85 * self._road_bgr
        if tracked:
            self._road_confirm_frames = min(100, self._road_confirm_frames + 1)

    def _segment_markings(
        self,
        roi_bgr: np.ndarray,
        gray_raw: np.ndarray,
        polarity: SurfacePolarity,
        trap_mask: np.ndarray,
        row_active: np.ndarray,
        road_interior: np.ndarray | None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        cfg = self._cfg
        roi_h, roi_w = roi_bgr.shape[:2]
        off_hue_map = self._off_hue_map(roi_bgr, gray_raw)

        work_gray = (255 - gray_raw) if polarity == SurfacePolarity.LIGHT_ON_DARK else gray_raw
        k_blur = max(3, int(cfg.blur_kernel) | 1)
        work_gray = cv2.GaussianBlur(work_gray, (k_blur, k_blur), 0)

        filter_borders = polarity == SurfacePolarity.DARK_ON_LIGHT
        eff_thresh = int(cfg.contrast_threshold)
        if filter_borders and self._road_bgr is not None:
            # When the camera faces a bright window, auto-exposure darkens the board surface
            # (e.g. road luma drops from ~125 down to ~65), scaling local marking contrast
            # down proportionally. Adapt threshold down only during under-exposed backlight.
            road_luma = float(self._road_bgr @ _LUMA_BGR)
            if road_luma < 110.0:
                eff_thresh = min(eff_thresh, max(13, int(round(eff_thresh * (road_luma / 110.0)))))

        enhanced = self._open_gaps(cv2.morphologyEx(work_gray, cv2.MORPH_BLACKHAT, self._morph_kernel))
        _, binary = cv2.threshold(enhanced, eff_thresh, 255, cv2.THRESH_BINARY)

        active_mask = trap_mask if road_interior is None else cv2.bitwise_and(trap_mask, road_interior)

        self._dash_centroids = np.empty((0, 2), dtype=np.float64)
        self._dash_ids = np.empty(0, dtype=np.int64)
        self._dash_columns = np.empty((0, 2), dtype=np.int64)
        self._dash_label_map = None

        if filter_borders:
            tall = self._open_gaps(cv2.morphologyEx(work_gray, cv2.MORPH_BLACKHAT, self._border_kernel))
            _, strokes = cv2.threshold(cv2.max(enhanced, tall), eff_thresh, 255, cv2.THRESH_BINARY)
            strokes = cv2.bitwise_and(strokes, active_mask)
            num_s, labels_s, stats_s, centroids_s = cv2.connectedComponentsWithStats(strokes, connectivity=8)
            long_enough = (stats_s[:, cv2.CC_STAT_WIDTH] > cfg.border_min_width_ratio * roi_w) | (
                stats_s[:, cv2.CC_STAT_HEIGHT] > cfg.max_dash_height_ratio * roi_h
            )
            long_enough[0] = False
            if cfg.dash_chain_z > 0.0:
                areas_s = stats_s[:, cv2.CC_STAT_AREA]
                short = (~long_enough) & (areas_s >= cfg.min_blob_area) & (areas_s <= cfg.max_blob_area)
                short[0] = False
                short &= ~self._off_hue_labels(off_hue_map, labels_s, areas_s)
                self._dash_centroids = centroids_s[short]
                self._dash_ids = np.flatnonzero(short)
                self._dash_label_map = labels_s
                first_col = stats_s[short, cv2.CC_STAT_LEFT]
                self._dash_columns = np.column_stack([first_col, first_col + stats_s[short, cv2.CC_STAT_WIDTH] - 1])
            if np.any(long_enough):
                long_enough &= ~self._off_hue_labels(off_hue_map, labels_s, stats_s[:, cv2.CC_STAT_AREA])
                lut_r = np.where(long_enough, np.arange(num_s), 0).astype(np.int32)
                rail_labels = _map_labels(lut_r, labels_s)
            else:
                rail_labels = np.zeros((roi_h, roi_w), dtype=np.int32)
        else:
            # On dark mats with white tape, suppress saturated colored curbs/grass.
            hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
            binary = cv2.bitwise_and(binary, cv2.inRange(hsv[:, :, 1], 0, 95))
            rail_labels = np.zeros((roi_h, roi_w), dtype=np.int32)

        binary = cv2.bitwise_and(binary, active_mask)

        # Suppress full-width horizontal glare or start/finish checkerboard rows.
        row_fill = cv2.reduce(binary, 1, cv2.REDUCE_SUM, dtype=cv2.CV_32F)[:, 0] / 255.0 / row_active
        bad_rows = row_fill > cfg.max_row_fill_ratio
        if np.any(bad_rows):
            binary[bad_rows, :] = 0

        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(binary, connectivity=8)
        max_stroke_w = cfg.max_dash_width_px_ratio * roi_w
        max_dash_h = (cfg.max_dash_height_ratio if filter_borders else 0.65) * roi_h
        off_hue = self._off_hue_labels(off_hue_map, labels, stats[:, cv2.CC_STAT_AREA])

        dash_lut = np.zeros(num_labels, dtype=np.uint8)
        border_lut = np.zeros(num_labels, dtype=np.uint8)
        for lbl in range(1, num_labels):
            area = int(stats[lbl, cv2.CC_STAT_AREA])
            bw = int(stats[lbl, cv2.CC_STAT_WIDTH])
            bh = int(stats[lbl, cv2.CC_STAT_HEIGHT])
            if area < cfg.min_blob_area or off_hue[lbl]:
                continue
            is_solid = bh > max_dash_h
            if cfg.border_fallback and filter_borders and is_solid and bw <= roi_w * 0.65:
                border_lut[lbl] = 255
            if area > cfg.max_blob_area or bw > max_stroke_w:
                continue
            if filter_borders and is_solid:
                continue
            dash_lut[lbl] = 255

        if not filter_borders and cfg.dash_chain_z > 0.0:
            keep_ids = np.flatnonzero(dash_lut > 0)
            if len(keep_ids):
                self._dash_centroids = centroids[keep_ids]
                self._dash_ids = keep_ids
                self._dash_label_map = labels
                first_col = stats[keep_ids, cv2.CC_STAT_LEFT]
                self._dash_columns = np.column_stack([first_col, first_col + stats[keep_ids, cv2.CC_STAT_WIDTH] - 1])

        dash_mask = _map_labels(dash_lut, labels)
        dash_mask[rail_labels > 0] = 0
        border_mask = _map_labels(border_lut, labels)
        return dash_mask, border_mask, rail_labels

    def _trace_rails(self, rail_labels: np.ndarray) -> list[np.ndarray]:
        points = cv2.findNonZero(rail_labels)
        if points is None or len(points) == 0:
            return []
        xs, ys = points.reshape(-1, 2).T
        lbl = rail_labels[ys, xs]
        max_lbl = int(lbl.max())
        roi_h, roi_w = rail_labels.shape[:2]
        lowest = np.full((max_lbl + 1, roi_w), -1, dtype=np.int64)
        lowest[lbl, xs] = ys
        rails: list[np.ndarray] = []
        min_depth = self._cam.focal_ratio * roi_w / _MAX_BORDER_Z
        horizon = self._horizon_row(roi_h)
        for lid in range(1, max_lbl + 1):
            low = lowest[lid]
            cols = np.flatnonzero(low >= 0)
            if len(cols) == 0:
                continue
            if float(low[cols].max()) - horizon < min_depth:
                continue
            mask_l = lbl == lid
            ys_l = ys[mask_l]
            v_span = int(ys_l.max() - ys_l.min())
            u_span = int(cols[-1] - cols[0])
            if v_span > u_span and v_span >= 12:
                # Steep / vertical border: sample row-by-row so tall rails keep full resolution.
                xs_l = xs[mask_l]
                row_sum = np.bincount(ys_l, weights=xs_l, minlength=roi_h)
                row_cnt = np.bincount(ys_l, minlength=roi_h)
                vs = np.flatnonzero(row_cnt > 0)[::3]
                if len(vs) >= 3:
                    us_f = row_sum[vs] / row_cnt[vs]
                    rails.append(np.column_stack([us_f, vs.astype(np.float64)]))
            else:
                us = cols[::4]
                if len(us) >= 3:
                    rails.append(np.column_stack([us, low[us]]).astype(np.float64))

        rails.sort(key=lambda r: float(np.min(r[:, 0])))
        joined: list[np.ndarray] = []
        for rail in rails:
            for i, prev in enumerate(joined):
                du, dv = rail[0] - prev[-1]
                if 0.0 <= du <= _JOIN_GAP_PX and abs(dv) <= 0.35 * _JOIN_GAP_PX:
                    joined[i] = np.vstack([prev, rail])
                    break
            else:
                joined.append(rail)
        return joined

    @staticmethod
    def _crosses_rail(rail_labels: np.ndarray, x0: float, y0: float, x1: float, y1: float) -> bool:
        steps = int(max(abs(x1 - x0), abs(y1 - y0))) + 1
        h, w = rail_labels.shape[:2]
        t = np.arange(steps) / max(steps - 1, 1)
        xs = np.rint(x0 + t * (x1 - x0)).astype(np.intp)
        ys = np.rint(y0 + t * (y1 - y0)).astype(np.intp)
        return bool(rail_labels[np.minimum(np.maximum(ys, 0), h - 1), np.minimum(np.maximum(xs, 0), w - 1)].any())

    def _border_pieces(self, rails: list[np.ndarray]) -> np.ndarray:
        found = np.zeros(len(self._dash_centroids), dtype=bool)
        if len(found) == 0 or not rails:
            return found
        ends = [tuple(rail[i]) for rail in rails for i in (0, -1)]
        left, right = self._dash_columns[:, 0], self._dash_columns[:, 1]
        while ends:
            x, y = ends.pop()
            gap = np.minimum(np.abs(left - x), np.abs(right - x))
            new = (~found) & (gap <= _JOIN_GAP_PX) & (np.abs(self._dash_centroids[:, 1] - y) <= _PIECE_MAX_DY_PX)
            found |= new
            for idx in np.flatnonzero(new):
                ends += [(left[idx], self._dash_centroids[idx, 1]), (right[idx], self._dash_centroids[idx, 1])]
        return found

    def _dash_ends(self, index: int, last: np.ndarray, roi_w: int, roi_h: int) -> tuple[np.ndarray, np.ndarray] | None:
        if self._dash_label_map is None:
            return None
        ys, xs = np.nonzero(self._dash_label_map == self._dash_ids[index])
        if len(ys) < 4:
            return None
        ground = np.column_stack(self._to_ground(xs, ys, roi_w, roi_h))
        mid = ground.mean(axis=0)
        _, _, axes = np.linalg.svd(ground - mid, full_matrices=False)
        along = (ground - mid) @ axes[0]
        travel = last[-1] - last[0]
        sign = 1.0 if float(axes[0] @ travel) >= 0.0 else -1.0
        half = 0.5 * float(along.max() - along.min())
        if half < _DASH_MIN_HALF_Z:
            return None
        return mid - sign * half * axes[0], mid + sign * half * axes[0]

    def _scan_bands(
        self,
        dash_mask: np.ndarray,
        border_mask: np.ndarray,
        rail_labels: np.ndarray,
        band_edges: np.ndarray,
        roi_w: int,
        gate_half: float,
        init_band_x: np.ndarray | None,
    ) -> tuple[list[float], list[float], list[float], int, bool]:
        num_bands = len(band_edges) - 1
        min_lane_w = self._cfg.min_lane_width_ratio * roi_w
        max_lane_w = self._cfg.max_lane_width_ratio * roi_w

        matched_ys: list[float] = []
        matched_xs: list[float] = []
        matched_ws: list[float] = []
        dash_hits = 0
        used_border_fallback = False

        chained_ref_x: float | None = None
        chained_ref_y: float | None = None
        prev_slope = (
            float(self._smoothed_poly[1])
            if (self._has_lock and self._smoothed_poly is not None)
            else 0.0
        )
        prev_slope = _clamp(prev_slope, -2.4, 2.4)
        has_rails = bool(np.any(rail_labels))
        bottom = float(dash_mask.shape[0] - 1)
        check_first = has_rails and init_band_x is not None and self._hold_count == 0
        origin: tuple[float, float] | None = None
        horizon = self._horizon_row(dash_mask.shape[0])
        focal = self._cam.focal_ratio * roi_w

        for b_idx in range(num_bands - 1, -1, -1):
            by1 = int(band_edges[b_idx])
            by2 = max(by1 + 1, int(band_edges[b_idx + 1]))
            yc = 0.5 * (by1 + by2 - 1)

            if chained_ref_x is not None and chained_ref_y is not None:
                shift = _clamp(prev_slope * (yc - chained_ref_y), -0.22 * roi_w, 0.22 * roi_w)
                pred_x = chained_ref_x + shift
                if init_band_x is not None and np.isfinite(init_band_x[b_idx]):
                    ref_x = 0.75 * pred_x + 0.25 * float(init_band_x[b_idx])
                else:
                    ref_x = pred_x
            elif init_band_x is not None and np.isfinite(init_band_x[b_idx]):
                ref_x = float(init_band_x[b_idx])
            else:
                ref_x = roi_w * 0.5

            dash_spans = _find_band_spans(dash_mask[by1:by2, :], min_pixels=2)
            gated = [sx for sx in dash_spans if abs(sx - ref_x) <= gate_half]
            if origin is None and check_first:
                gated = [sx for sx in gated if not self._crosses_rail(rail_labels, sx, bottom, sx, yc)]
            if gated:
                best_x = min(gated, key=lambda sx: abs(sx - ref_x))
                if origin is not None and (focal / max(yc - horizon, 1.0) - focal / max(origin[1] - horizon, 1.0)) > _BAND_MAX_GAP_Z:
                    break
                if has_rails and origin is not None and self._crosses_rail(rail_labels, *origin, best_x, yc):
                    break
                origin = (best_x, yc)
                matched_ys.append(yc)
                matched_xs.append(best_x)
                matched_ws.append(1.0)
                dash_hits += 1
                chained_ref_x = best_x
                chained_ref_y = yc
                continue

            if self._cfg.border_fallback:
                border_spans = _find_band_spans(border_mask[by1:by2, :], min_pixels=2)
                lefts = [bx for bx in border_spans if bx < ref_x]
                rights = [bx for bx in border_spans if bx > ref_x]
                if lefts and rights:
                    xl = max(lefts)
                    xr = min(rights)
                    lane_w = xr - xl
                    if min_lane_w <= lane_w <= max_lane_w:
                        mid_x = 0.5 * (xl + xr)
                        if has_rails and origin is not None and self._crosses_rail(rail_labels, *origin, mid_x, yc):
                            break
                        if abs(mid_x - ref_x) <= gate_half * 1.4:
                            origin = (mid_x, yc)
                            matched_ys.append(yc)
                            matched_xs.append(mid_x)
                            matched_ws.append(0.5)
                            chained_ref_x = mid_x
                            chained_ref_y = yc
                            used_border_fallback = True

        return matched_ys, matched_xs, matched_ws, dash_hits, used_border_fallback

    def _path_from_dashes(
        self, rail_labels: np.ndarray, rails: list[np.ndarray], roi_w: int, roi_h: int
    ) -> tuple[float, list[float], list[float]] | None:
        if self._path_px is None or self._path_age > _PATH_MAX_AGE or not len(self._dash_centroids):
            return None
        pts = self._dash_centroids
        dash = np.column_stack(self._to_ground(pts[:, 0], pts[:, 1], roi_w, roi_h))
        last = np.column_stack(self._to_ground(self._path_px[:, 0], self._path_px[:, 1], roi_w, roi_h))
        t = np.arange(0.0, len(last) - 1 + 1e-6, 0.1)
        line = np.column_stack([np.interp(t, np.arange(len(last)), last[:, k]) for k in (0, 1)])
        off = np.min(np.hypot(dash[:, None, 0] - line[None, :, 0], dash[:, None, 1] - line[None, :, 1]), axis=1)
        usable = (dash[:, 1] < _CHAIN_MAX_Z) & (~self._border_pieces(rails))
        near = np.flatnonzero(usable & (off < _PATH_MATCH_Z))
        if not len(near):
            return None
        ends = None
        first = int(near[0])
        for cand in near[np.argsort(np.hypot(dash[near, 0], dash[near, 1]))]:
            ends = self._dash_ends(int(cand), last, roi_w, roi_h)
            if ends is not None:
                first = int(cand)
                break
        if ends is None:
            return None
        nodes = [ends[0], ends[1]]
        step = ends[1] - ends[0]
        direction = step / max(float(np.hypot(*step)), 1e-6)
        free = usable.copy()
        free[first] = False
        while len(nodes) < 2 + _PATH_MAX_DASHES:
            gap = dash - nodes[-1]
            dist = np.maximum(np.hypot(gap[:, 0], gap[:, 1]), 1e-6)
            align = (gap @ direction) / dist
            cost = np.where(
                free & (dist < self._cfg.max_chain_gap_z) & (align > _PATH_MIN_ALIGN),
                dist * (2.0 - align),
                np.inf,
            )
            nxt = int(np.argmin(cost))
            if not np.isfinite(cost[nxt]):
                break
            a = self._to_image(np.array([nodes[-1][0]]), np.array([nodes[-1][1]]), roi_w, roi_h)
            if self._crosses_rail(rail_labels, float(a[0][0]), float(a[1][0]), float(pts[nxt, 0]), float(pts[nxt, 1])):
                break
            nodes.append(dash[nxt])
            direction = gap[nxt] / dist[nxt]
            free[nxt] = False

        path = np.array(nodes)
        path = np.vstack([path, path[-1] + direction * np.arange(1, 9)[:, None] * 0.25])
        row_la = (1.0 - self._cfg.lookahead_ratio) * max(roi_h - 1, 1)
        reach = self._cam.focal_ratio * roi_w / max(row_la - self._horizon_row(roi_h), 1.0)
        beyond = np.flatnonzero(np.hypot(path[:, 0], path[:, 1]) >= reach)
        k = int(beyond[0]) if len(beyond) else len(path) - 1
        aim = path[k]
        if k > 0:
            r0, r1 = float(np.hypot(*path[k - 1])), float(np.hypot(*path[k]))
            if r1 > r0:
                aim = path[k - 1] + (path[k] - path[k - 1]) * min(1.0, max(0.0, (reach - r0) / (r1 - r0)))
        bearing = float(np.clip(math.atan2(aim[0], max(aim[1], 0.05)), -1.3, 1.3))
        target_x = float(np.clip(roi_w * 0.5 + self._cam.focal_ratio * roi_w * math.tan(bearing), 0.0, roi_w - 1.0))
        us, vs = self._to_image(path[: len(nodes), 0], path[: len(nodes), 1], roi_w, roi_h)
        return target_x, [float(v) for v in vs], [float(u) for u in us]

    def _path_from_rail(
        self, rails: list[np.ndarray], roi_w: int, roi_h: int
    ) -> tuple[float, list[float], list[float]] | None:
        """Geometric normal-offset pure-pursuit from a single border during tight hairpin gaps."""
        if self._rail_only_frames >= self._cfg.max_rail_only_frames:
            return None
        half = self._lane_half or 1.0
        tracks: list[tuple[float, np.ndarray, np.ndarray]] = []
        kernel = np.ones(5) / 5.0
        for rail in rails:
            if len(rail) < 8:
                continue
            gx, gz = self._to_ground(rail[:, 0], rail[:, 1], roi_w, roi_h)
            gx = np.convolve(gx, kernel, mode="valid")
            gz = np.convolve(gz, kernel, mode="valid")
            tracks.append((float(np.min(np.hypot(gx, gz))), gx, gz))
        if not tracks:
            return None
        tracks.sort(key=lambda t: t[0])
        chosen = tracks[1] if len(tracks) > 1 and tracks[0][0] < 0.35 * half else tracks[0]
        _, gx, gz = chosen
        if gz[0] > gz[-1]:
            gx, gz = gx[::-1], gz[::-1]
        tx, tz = np.gradient(gx), np.gradient(gz)
        norm = np.maximum(np.hypot(tx, tz), 1e-6)
        nx, nz = -tz / norm, tx / norm
        side = 1.0 if float(np.median(-(nx * gx + nz * gz))) >= 0.0 else -1.0
        cx, cz = gx + side * half * nx, gz + side * half * nz

        steps = np.arange(1, 13) * 0.25
        k = min(4, len(cx) - 1)
        dx, dz = gx[-1] - gx[-1 - k], gz[-1] - gz[-1 - k]
        scale = max(math.hypot(dx, dz), 1e-6)
        cx = np.concatenate([cx, cx[-1] + steps * dx / scale])
        cz = np.concatenate([cz, cz[-1] + steps * dz / scale])

        row_la = (1.0 - self._cfg.lookahead_ratio) * max(roi_h - 1, 1)
        focal = self._cam.focal_ratio * roi_w
        reach = focal / max(row_la - self._horizon_row(roi_h), 1.0)
        dist = np.hypot(cx, cz)
        start = int(np.argmin(dist))
        beyond = np.flatnonzero(dist[start:] >= reach)
        idx = start + int(beyond[0]) if len(beyond) else len(cx) - 1
        bearing = float(np.clip(math.atan2(cx[idx], max(cz[idx], 0.05)), -1.3, 1.3))
        target_x = float(np.clip(roi_w * 0.5 + focal * math.tan(bearing), 0.0, roi_w - 1.0))

        # Guard: an inferred single-rail offset must NEVER flip an active hard turn to the opposite side.
        cand_err = (target_x - roi_w * 0.5) / max(roi_w * 0.5, 1.0)
        if abs(self._smoothed_error) > 0.45 and cand_err * self._smoothed_error < -0.05:
            return None

        marker = (target_x, [float(roi_h - 1)], [target_x])
        visible = np.flatnonzero(cz[start : idx + 1] > _NEAR_Z) + start
        if len(visible) < 2:
            return marker
        us, vs = self._to_image(cx[visible], cz[visible], roi_w, roi_h)
        ok = (us >= 0) & (us < roi_w) & (vs >= 0) & (vs < roi_h)
        if np.count_nonzero(ok) < 2:
            return marker
        return target_x, [float(v) for v in vs[ok]], [float(u) for u in us[ok]]

    def _learn_lane_half(
        self, rails: list[np.ndarray], ys: list[float], xs: list[float], roi_w: int, roi_h: int
    ) -> None:
        if not rails or not ys:
            return
        dx, dz = self._to_ground(np.array(xs), np.array(ys), roi_w, roi_h)
        near = dz < 4.0
        if not np.any(near):
            return
        pts = np.vstack(rails)
        gx, gz = self._to_ground(pts[:, 0], pts[:, 1], roi_w, roi_h)
        dists = np.min(np.hypot(gx[:, None] - dx[near], gz[:, None] - dz[near]), axis=0)
        val = float(np.median(dists))
        if 0.6 <= val <= 1.6:
            prev = self._lane_half if self._lane_half is not None else 1.0
            self._lane_half = 0.95 * prev + 0.05 * val

    def _crossing_push(self, rails: list[np.ndarray], roi_w: int, roi_h: int, half: float) -> float:
        start_z, full_z = self._cfg.turn_in_start_z, self._cfg.turn_in_full_z
        if start_z <= full_z:
            return 0.0
        best_z = start_z
        push = 0.0
        for rail in rails:
            gx, gz = self._to_ground(rail[:, 0], rail[:, 1], roi_w, roi_h)
            ahead = np.abs(gx) < 0.4 * half
            if not np.any(ahead) or gx.min() > -0.4 * half or gx.max() < 0.4 * half:
                continue
            z = float(np.min(gz[ahead]))
            turn_side = -1.0 if gx[int(np.argmin(gz))] > 0.0 else 1.0
            z -= self._cfg.turn_in_left_extra_z if turn_side < 0.0 else 0.0
            if z < best_z:
                best_z = z
                push = turn_side * min(1.0, (start_z - z) / max(start_z - full_z, 1e-3))
        return push

    def _wall_side(self, rails: list[np.ndarray], roi_w: int, roi_h: int) -> float:
        turn = self._smoothed_error
        if abs(turn) < _WALL_MIN_ERROR:
            return 0.0
        kernel = np.ones(5) / 5.0
        best, side = _EDGE_Z, 0.0
        for rail in rails:
            rail_in = rail[rail[:, 1] < roi_h - 2]
            if len(rail_in) < 8:
                continue
            gx, gz = self._to_ground(rail_in[:, 0], rail_in[:, 1], roi_w, roi_h)
            gx, gz = np.convolve(gx, kernel, mode="valid"), np.convolve(gz, kernel, mode="valid")
            near = int(np.argmin(np.hypot(gx, gz)))
            if gz[near] >= best:
                continue
            tx, tz = float(np.gradient(gx)[near]), float(np.gradient(gz)[near])
            norm = max(math.hypot(tx, tz), 1e-6)
            normal_x, normal_z = -tz / norm, tx / norm
            if normal_x * gx[near] + normal_z * gz[near] > 0.0:
                normal_x = -normal_x
            best = float(gz[near])
            toward = math.copysign(1.0, turn)
            side = toward if (toward * normal_x > _WALL_MIN_SLOPE and toward * gx[near] > _WALL_MIN_X) else 0.0
        return side

    def _edge_and_preview(
        self,
        rails: list[np.ndarray],
        ys: list[float],
        xs: list[float],
        roi_w: int,
        roi_h: int,
    ) -> tuple[float, float, float, float]:
        half = self._lane_half or 1.0
        bias = 0.0
        preview = 0.0
        heading = 0.0
        turn_in = 0.0
        if rails:
            pts = np.vstack(rails)
            gx, gz = self._to_ground(pts[:, 0], pts[:, 1], roi_w, roi_h)
            near = gz < self._cfg.border_margin_z
            margin = max(self._cfg.border_clearance_x * half, 0.15)
            left = near & (gx < 0.0)
            right = near & (gx >= 0.0)
            push_right = max(0.0, 1.0 + float(np.max(gx[left])) / margin) if np.any(left) else 0.0
            push_left = max(0.0, 1.0 - float(np.min(gx[right])) / margin) if np.any(right) else 0.0
            push = push_right - push_left
            ahead = np.abs(gx) < 0.4 * half
            if np.any(ahead):
                preview = (_FAR_Z - float(np.min(gz[ahead]))) / (_FAR_Z - _BRAKE_Z)
            crossing = self._crossing_push(rails, roi_w, roi_h, half)
            push += crossing
            turn_in = self._cfg.turn_in_bias * crossing
            bias = self._cfg.max_edge_bias * _clamp(push, -1.0, 1.0)
        if len(ys) >= 2:
            gx2, gz2 = self._to_ground(np.array(xs), np.array(ys), roi_w, roi_h)
            i_near, i_far = int(np.argmin(gz2)), int(np.argmax(gz2))
            angle = math.atan2(gx2[i_far] - gx2[i_near], max(gz2[i_far] - gz2[i_near], 1e-3))
            heading = _clamp(angle / (0.25 * math.pi), -1.0, 1.0)
            preview = max(preview, abs(heading))
        return bias, _clamp(preview, 0.0, 1.0), heading, turn_in

    def _clear_ahead(
        self, rails: list[np.ndarray], ys: list[float], xs: list[float], roi_w: int, roi_h: int
    ) -> float:
        corridor = 0.4 * (self._lane_half or 1.0)
        crossing = _FAR_Z
        seen = 0.0
        for rail in rails:
            gx, gz = self._to_ground(rail[:, 0], rail[:, 1], roi_w, roi_h)
            seen = max(seen, float(np.max(gz)))
            across = np.abs(gx) < corridor
            if np.any(across):
                crossing = min(crossing, float(np.min(gz[across])))
        if ys:
            seen = max(seen, float(np.max(self._to_ground(np.array(xs), np.array(ys), roi_w, roi_h)[1])))
        return min(crossing, seen)

    def _dash_chain_heading(
        self,
        rail_labels: np.ndarray,
        rails: list[np.ndarray],
        start: tuple[float, float] | None,
        roi_w: int,
        roi_h: int,
    ) -> tuple[float, float] | None:
        pts = self._dash_centroids
        if len(pts) < 2:
            return None
        border_frag = self._border_pieces(rails)
        gx, gz = self._to_ground(pts[:, 0], pts[:, 1], roi_w, roi_h)
        usable = (gz < _CHAIN_MAX_Z) & (~border_frag)
        pts, ground = pts[usable], np.column_stack([gx, gz])[usable]
        if len(pts) < 2:
            return None
        if start is not None:
            dists_px = np.hypot(pts[:, 0] - start[0], pts[:, 1] - start[1])
            first = int(np.argmin(dists_px))
            if dists_px[first] > 0.30 * roi_w:
                return None
        else:
            if self._has_lock:
                # When locked without a near dash anchor, do not let an unseeded stray blob hijack heading.
                return None
            first = int(np.argmin(np.hypot(ground[:, 0], ground[:, 1])))
            if self._crosses_rail(rail_labels, 0.5 * roi_w, roi_h - 1.0, float(pts[first, 0]), float(pts[first, 1])):
                return None

        free = np.ones(len(pts), dtype=bool)
        free[first] = False
        path = [np.zeros(2), ground[first]]
        length = float(np.hypot(*ground[first]))
        direction = np.array([0.0, 1.0])
        current = first
        left_reach = self._cfg.dash_chain_z + self._cfg.turn_in_left_extra_z
        far_reach = max(left_reach, self._cfg.wide_entry_z if self._cfg.wide_entry_bias > 0.0 else 0.0)
        while length < far_reach:
            step = ground - ground[current]
            dist = np.maximum(np.hypot(step[:, 0], step[:, 1]), 1e-6)
            align = (step @ direction) / dist
            min_align = self._cfg.min_chain_align if len(path) > 2 else 0.0
            cost = np.where(
                free & (dist < self._cfg.max_chain_gap_z) & (align > min_align),
                dist * (2.0 - align),
                np.inf,
            )
            nxt = int(np.argmin(cost))
            if not np.isfinite(cost[nxt]) or self._crosses_rail(
                rail_labels, float(pts[current, 0]), float(pts[current, 1]), float(pts[nxt, 0]), float(pts[nxt, 1])
            ):
                break
            path.append(ground[nxt])
            length += float(dist[nxt])
            direction = step[nxt] / dist[nxt]
            free[nxt] = False
            current = nxt
        if len(path) < 3:
            return None
        nodes = np.array(path)
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(nodes, axis=0).T))])
        reach = np.minimum([self._cfg.dash_chain_z, left_reach, far_reach], along[-1])
        x = np.interp(reach, along, nodes[:, 0])
        z = np.interp(reach, along, nodes[:, 1])
        bearing = np.arctan2(x, np.maximum(z, 1e-3)) / (0.25 * math.pi)
        side = 1 if bearing[1] < min(float(bearing[0]), 0.0) else 0
        near_b, far_b = np.clip([bearing[side], bearing[2]], -1.0, 1.0)
        return float(near_b), float(far_b)

    @staticmethod
    def _fit_centerline(ys: list[float], xs: list[float], ws: list[float]) -> np.ndarray:
        lin = np.polyfit(np.asarray(ys, dtype=np.float64), np.asarray(xs, dtype=np.float64), 1, w=np.asarray(ws, dtype=np.float64))
        return np.array([0.0, float(lin[0]), float(lin[1])], dtype=np.float64)

    def _build_full_coords(
        self,
        coeffs: np.ndarray,
        roi_w: int,
        roi_h: int,
        roi_y0: int,
        scale_x: float,
        scale_y: float,
        orig_w: int,
        orig_h: int,
        matched_ys: list[float] | None = None,
        matched_xs: list[float] | None = None,
        keep_order: bool = False,
    ) -> tuple[tuple[tuple[int, int], ...], tuple[int, int], float, float]:
        y_min = float(min(matched_ys)) if matched_ys else 0.0
        y_max = float(max(matched_ys)) if matched_ys else float(max(roi_h - 1, 1))

        if matched_ys and matched_xs:
            pts = list(zip(matched_ys, matched_xs))
            if not keep_order:
                pts.sort(key=lambda p: p[0], reverse=True)
            polyline = [
                (
                    int(round(max(0.0, min(orig_w - 1.0, float(xv) * scale_x)))),
                    int(round(max(0.0, min(orig_h - 1.0, (roi_y0 + float(yv)) * scale_y)))),
                )
                for yv, xv in pts
            ]
        else:
            y_samples = np.linspace(y_max, y_min, num=8)
            x_samples = np.polyval(coeffs, y_samples)
            polyline = [
                (
                    int(round(max(0.0, min(orig_w - 1.0, float(xv) * scale_x)))),
                    int(round(max(0.0, min(orig_h - 1.0, (roi_y0 + float(yv)) * scale_y)))),
                )
                for yv, xv in zip(y_samples, x_samples)
            ]

        y_la_raw = (1.0 - self._cfg.lookahead_ratio) * max(roi_h - 1, 1)
        y_la = max(y_min, min(y_max, y_la_raw))
        c2, c1, c0 = coeffs.tolist()
        x_la = (c2 * y_la + c1) * y_la + c0
        la_fx = int(round(max(0.0, min(orig_w - 1.0, x_la * scale_x))))
        la_fy = int(round(max(0.0, min(orig_h - 1.0, (roi_y0 + y_la) * scale_y))))

        half_w = max(roi_w * 0.5, 1.0)
        lat_err = _clamp((x_la - half_w) / half_w, -1.0, 1.0)

        x_top = (c2 * y_min + c1) * y_min + c0
        x_bot = (c2 * y_max + c1) * y_max + c0
        curvature = _clamp((x_top - x_bot) / max(roi_w * 2.0, 1.0), -1.0, 1.0)
        if not math.isfinite(curvature):
            curvature = 0.0
        return tuple(polyline), (la_fx, la_fy), lat_err, curvature

    @staticmethod
    def _border_overlay(
        rails: list[np.ndarray], roi_w: int, roi_y0: int, scale_x: float, scale_y: float
    ) -> tuple[tuple[tuple[int, int], ...], tuple[tuple[int, int], ...]]:
        sides: list[np.ndarray | None] = [None, None]
        for rail in rails:
            side = 0 if rail[int(np.argmax(rail[:, 1])), 0] < roi_w * 0.5 else 1
            cur = sides[side]
            if cur is None or rail[:, 1].max() > cur[:, 1].max():
                sides[side] = rail
        left, right = (
            ()
            if rail is None
            else tuple(
                zip(
                    np.rint(rail[:, 0] * scale_x).astype(int).tolist(),
                    np.rint((roi_y0 + rail[:, 1]) * scale_y).astype(int).tolist(),
                )
            )
            for rail in sides
        )
        return left, right

    def _confirms(self, raw_err: float) -> bool:
        assert self._jump_cand_err is not None
        step = raw_err - self._jump_cand_err
        away = self._jump_cand_err - self._smoothed_error
        return abs(step) <= 0.15 or (step * away > 0.0 and abs(step) <= self._cfg.confirm_sweep)

    def _limited_error(self, dt: float) -> float:
        err = _clamp(self._smoothed_error, -1.0, 1.0)
        if self._cfg.max_err_rate > 0.0 and self._has_shown_err:
            limit = self._cfg.max_err_rate * dt
            err = max(self._shown_error - limit, min(self._shown_error + limit, err))
        self._shown_error = err
        self._has_shown_err = self._has_init_err
        return err

    def detect(self, packet: FramePacket) -> LaneObservation:
        frame = packet.image
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            return self._coast_or_lost("invalid_frame", dt=_NOMINAL_DT_S)

        cfg = self._cfg
        orig_h, orig_w = frame.shape[:2]
        work_w = min(cfg.work_width, orig_w) if orig_w > 0 else cfg.work_width
        work_h = max(16, int(round(orig_h * work_w / max(orig_w, 1))))
        scale_x = orig_w / float(work_w)
        scale_y = orig_h / float(work_h)

        roi_y0 = max(0, min(work_h - 8, int(round(cfg.roi_top * work_h))))
        roi_y1 = max(roi_y0 + 8, min(work_h, int(round(cfg.roi_bottom * work_h))))

        # Crop source rows before downsizing so we do not resize the top sky/ceiling half.
        src_y0 = max(0, int(math.floor(roi_y0 * scale_y)))
        src_y1 = min(orig_h, int(math.ceil(roi_y1 * scale_y)))
        roi_h = roi_y1 - roi_y0
        roi_w = work_w
        roi_bgr = cv2.resize(frame[src_y0:src_y1], (roi_w, roi_h), interpolation=cv2.INTER_AREA)

        dt = _NOMINAL_DT_S if self._last_time is None else (packet.timestamp - self._last_time)
        dt = max(_NOMINAL_DT_S, min(_MAX_DT_S, dt))
        self._last_time = packet.timestamp
        self._path_age += 1

        trap_mask, row_active = self._get_trapezoid_mask(roi_h, roi_w)
        active_total = float(np.sum(row_active))

        gray_raw = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
        gray_pol = cv2.GaussianBlur(gray_raw, (5, 5), 0)
        was_tracked = self._has_lock and self._hold_count == 0 and not self._dashes_only
        if self._polarity_est.update(gray_pol, self._road_bgr, tracking=was_tracked):
            self._drop_lock()
            self._hold_count = cfg.max_hold_frames + 1
            self._lane_half = None
            self._road_bgr = None
            self._road_confirm_frames = 0
        polarity = self._polarity_est.polarity

        if self._road_bgr is None:
            self._update_road_color(roi_bgr, np.zeros((roi_h, roi_w), dtype=np.uint8), tracked=False)

        road_interior, left_board = self._compute_road_interior_mask(roi_bgr, trap_mask, active_total)
        if left_board:
            return self._coast_or_lost("off_road_surface", polarity=polarity, dt=dt)

        dash_mask, border_mask, rail_labels = self._segment_markings(
            roi_bgr, gray_raw, polarity, trap_mask, row_active, road_interior
        )
        rails = self._trace_rails(rail_labels)
        left_pts, right_pts = self._border_overlay(rails, roi_w, roi_y0, scale_x, scale_y)

        num_bands = max(4, int(cfg.num_scanlines))
        band_edges = np.linspace(0, roi_h, num=num_bands + 1, dtype=int)
        gating_mult = 1.0 if (self._has_lock and self._hold_count == 0) else min(
            1.8, 1.0 + 0.12 * min(self._hold_count, 6)
        )
        gate_half = cfg.gating_width_ratio * roi_w * gating_mult
        init_band_x = self._smoothed_band_x if self._has_lock else None

        matched_ys, matched_xs, matched_ws, dash_hits, used_border_fallback = self._scan_bands(
            dash_mask, border_mask, rail_labels, band_edges, roi_w, gate_half, init_band_x
        )

        confidence = float(min(1.0, sum(matched_ws) / max(num_bands, 1)))
        from_rail = False
        rail_target_x = 0.0
        note = "border_midpoint" if used_border_fallback else "scanline_dashes"

        weak = len(matched_ys) < 2 or confidence < cfg.min_confidence
        short = (
            not weak
            and min(matched_ys) > (1.0 - cfg.lookahead_ratio) * (roi_h - 1) + 0.5 * roi_h / num_bands
        )
        from_dashes = (
            self._path_from_dashes(rail_labels, rails, roi_w, roi_h)
            if self._has_lock and (weak or short)
            else None
        )
        self._dashes_only = from_dashes is not None

        if from_dashes is not None:
            rail_target_x, matched_ys, matched_xs = from_dashes
            used_border_fallback = False
            from_rail = True
            confidence = max(confidence, cfg.min_confidence)
            note = "dash_pursuit"
            self._rail_only_frames = 0
        elif weak:
            if self._has_lock and cfg.border_fallback and cfg.single_border_fallback:
                rail_path = self._path_from_rail(rails, roi_w, roi_h)
                if rail_path is not None:
                    rail_target_x, matched_ys, matched_xs = rail_path
                    used_border_fallback = True
                    from_rail = True
                    note = "rail_pursuit"
                    self._rail_only_frames += 1
        else:
            if dash_hits >= 2:
                self._rail_only_frames = 0
            else:
                self._rail_only_frames += 1
            if not used_border_fallback:
                self._learn_lane_half(rails, matched_ys, matched_xs, roi_w, roi_h)

        if self._rail_only_frames > cfg.max_rail_only_frames:
            return self._coast_or_lost(
                "rail_limit",
                polarity=polarity,
                dt=dt,
                left_px=left_pts,
                right_px=right_pts,
            )

        matched_count = min(len(matched_ys), num_bands)
        edge_bias, preview_turn, heading, turn_in = self._edge_and_preview(
            rails, matched_ys, matched_xs, roi_w, roi_h
        )
        clear_ahead = self._clear_ahead(rails, matched_ys, matched_xs, roi_w, roi_h)
        if from_rail and len(matched_ys) < 2:
            bearing = math.atan2(rail_target_x - 0.5 * roi_w, self._cam.focal_ratio * roi_w)
            heading = _clamp(bearing / (0.25 * math.pi), -1.0, 1.0)
        if cfg.dash_chain_z > 0.0:
            near_seed = (matched_xs[0], matched_ys[0]) if (matched_ys and not used_border_fallback) else None
            chained = self._dash_chain_heading(rail_labels, rails, near_seed, roi_w, roi_h)
            if chained is not None:
                c_hdg, far_hdg = chained
                # Never let a far dash chain oppose a strong lateral recovery error.
                if not (self._has_lock and abs(self._smoothed_error) > 0.58 and c_hdg * self._smoothed_error < -0.10):
                    heading = c_hdg
                    turn_in -= cfg.wide_entry_bias * _clamp(far_hdg - c_hdg, -1.0, 1.0)
                    if note == "scanline_dashes":
                        note = "dash_chain"

        wall = self._wall_side(rails, roi_w, roi_h) if self._has_lock else 0.0
        if wall != 0.0:
            edge_bias = wall * cfg.max_edge_bias
            turn_in = 0.0
            preview_turn = 1.0
            if heading * wall <= 0.0:
                heading = wall

        self._smoothed_heading += 0.50 * (heading - self._smoothed_heading)
        self._smoothed_bias += 0.25 * (edge_bias - self._smoothed_bias)
        self._smoothed_turn_in += 0.50 * (turn_in - self._smoothed_turn_in)
        total_bias = self._smoothed_bias + self._smoothed_turn_in
        self._smoothed_clear = clear_ahead

        accepted = False
        raw_poly: np.ndarray | None = None
        jump_rejected = False
        if from_rail or (matched_count >= 2 and confidence >= cfg.min_confidence):
            raw_poly = (
                np.array([0.0, 0.0, rail_target_x], dtype=np.float64)
                if from_rail
                else self._fit_centerline(matched_ys, matched_xs, matched_ws)
            )
            _, _, raw_err, _ = self._build_full_coords(
                raw_poly,
                roi_w,
                roi_h,
                roi_y0,
                scale_x,
                scale_y,
                orig_w,
                orig_h,
                matched_ys=matched_ys,
                matched_xs=matched_xs,
                keep_order=from_rail,
            )
            if self._has_lock and abs(raw_err - self._smoothed_error) > cfg.max_error_jump:
                if self._jump_cand_err is not None and self._confirms(raw_err):
                    self._jump_cand_count += 1
                else:
                    self._jump_cand_count = 1
                self._jump_cand_err = raw_err
                if self._jump_cand_count >= cfg.reacquire_frames:
                    accepted = True
                else:
                    jump_rejected = True
            else:
                accepted = True
                self._jump_cand_count = 0
                self._jump_cand_err = None

        if accepted and raw_poly is not None:
            alpha = cfg.ema_alpha
            if not self._has_init_err or self._smoothed_poly is None:
                self._smoothed_poly = raw_poly.copy()
            else:
                self._smoothed_poly = alpha * raw_poly + (1.0 - alpha) * self._smoothed_poly

            polyline, la_pt, sm_raw_err, sm_raw_curv = self._build_full_coords(
                self._smoothed_poly,
                roi_w,
                roi_h,
                roi_y0,
                scale_x,
                scale_y,
                orig_w,
                orig_h,
                matched_ys=matched_ys,
                matched_xs=matched_xs,
                keep_order=from_rail,
            )
            self._last_polyline = polyline
            self._last_target = la_pt
            if not used_border_fallback and len(matched_ys) >= 2:
                self._path_px = np.column_stack([matched_xs, matched_ys])
                self._path_age = 0
            if not self._has_init_err:
                self._smoothed_error = sm_raw_err
                self._smoothed_curv = sm_raw_curv
                self._has_init_err = True
            else:
                self._smoothed_error = alpha * sm_raw_err + (1.0 - alpha) * self._smoothed_error
                self._smoothed_curv = alpha * sm_raw_curv + (1.0 - alpha) * self._smoothed_curv

            band_ys = np.array(
                [0.5 * (band_edges[i] + max(band_edges[i] + 1, band_edges[i + 1]) - 1) for i in range(num_bands)]
            )
            self._smoothed_band_x = np.polyval(self._smoothed_poly, band_ys)
            self._hold_count = 0
            self._has_lock = True

            if not from_rail and dash_hits >= 2:
                all_marks = dash_mask | border_mask | ((rail_labels > 0).astype(np.uint8) * 255)
                self._update_road_color(roi_bgr, all_marks, tracked=True)

            return LaneObservation(
                state=TrackingState.TRACKING,
                lateral_error=self._limited_error(dt),
                preview_heading=self._smoothed_heading,
                curvature=self._smoothed_curv,
                edge_bias=total_bias,
                preview_turn=preview_turn,
                clear_ahead_z=self._smoothed_clear,
                confidence=confidence,
                polarity=polarity,
                center_pixels=polyline,
                left_border_pixels=left_pts,
                right_border_pixels=right_pts,
                target_pixel=la_pt,
                dash_count=max(dash_hits, len(matched_ys) if not used_border_fallback else 0),
                note=note,
            )

        reason = "jump_rejected" if jump_rejected else ("low_confidence" if matched_count == 1 else "no_lane")
        return self._coast_or_lost(
            reason,
            polarity=polarity,
            dt=dt,
            edge_bias=total_bias,
            preview_turn=preview_turn,
            wall_z=clear_ahead,
            left_px=left_pts,
            right_px=right_pts,
        )

    def _coast_or_lost(
        self,
        reason: str,
        *,
        polarity: SurfacePolarity | None = None,
        dt: float = _NOMINAL_DT_S,
        edge_bias: float = 0.0,
        preview_turn: float = 0.0,
        wall_z: float = 0.0,
        left_px: tuple[tuple[int, int], ...] = (),
        right_px: tuple[tuple[int, int], ...] = (),
    ) -> LaneObservation:
        cfg = self._cfg
        pol = polarity or self._polarity_est.polarity
        self._hold_count += 1

        if self._has_lock and self._last_polyline and self._hold_count <= cfg.max_hold_frames:
            decay = cfg.hold_decay
            self._smoothed_error *= decay
            self._smoothed_curv *= decay
            conf = max(0.05, 0.32 * (decay ** self._hold_count))
            return LaneObservation(
                state=TrackingState.HOLDING,
                lateral_error=self._limited_error(dt),
                preview_heading=self._smoothed_heading,
                curvature=self._smoothed_curv,
                edge_bias=edge_bias,
                preview_turn=preview_turn,
                clear_ahead_z=wall_z,
                confidence=conf,
                polarity=pol,
                center_pixels=self._last_polyline,
                left_border_pixels=left_px,
                right_border_pixels=right_px,
                target_pixel=self._last_target,
                note=f"holding:{reason}",
            )

        self._smoothed_error *= cfg.lost_decay
        self._smoothed_curv *= cfg.lost_decay
        if abs(self._smoothed_error) < 1e-4:
            self._smoothed_error = 0.0
        if abs(self._smoothed_curv) < 1e-4:
            self._smoothed_curv = 0.0
        self._drop_lock()

        return LaneObservation(
            state=TrackingState.LOST,
            lateral_error=self._limited_error(dt),
            preview_heading=self._smoothed_heading,
            curvature=self._smoothed_curv,
            edge_bias=0.0,
            preview_turn=0.0,
            clear_ahead_z=wall_z,
            confidence=0.0,
            polarity=pol,
            left_border_pixels=left_px,
            right_border_pixels=right_px,
            note=f"lost:{reason}",
        )
