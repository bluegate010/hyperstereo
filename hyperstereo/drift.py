"""Heading-drift tracker: keeps the two cameras' yaw locked after calibration, from images alone.

Mutual-sighting calibration (calibration.py) makes the cameras parallel at one moment,
but each heading reference then wanders (about 0.1-0.3 deg per minute in the sim's
guess). Re-calibrating means leaving stereo, so this tracks the wander continuously:

1. Right after a calibration the relative yaw is known (about 0), so the disparity of
   each matched feature gives its true depth. Features from every frame in the first
   2 s are stored as a world-frame point cloud: a small terrain model of what's in
   view, built from the stereo pair itself. Using several frames averages out each
   frame's gimbal jitter, which a single reference frame would lock in.
2. On every later frame, the cloud plus the RTK poses predicts each feature's
   disparity. The weighted median of (observed - predicted) is the yaw that has
   appeared since calibration, and it's corrected as a rotation. This is the same
   estimator as the DEM method (stereo.auto_convergence), with the cloud as its depth
   source.
3. When the view moves on and fewer than half the features find a cloud point, the
   current (already drift-corrected) frame's features are added to the cloud.

Because it measures every frame, it also removes per-frame gimbal jitter, which the
calibration alone can't. It can't remove the calibration residual: the cloud is built
assuming that alignment, so the tracker holds it.

The tracker's yaw is fed back into the rectifier (FeatureRectifier.estimate(yaw_deg=
tracker.yaw_deg)), so pitch and roll are fitted with the right yaw. Holding yaw at 0
while the cameras have drifted biases the pitch/roll fit, and that roughly doubles the
error.
"""
from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .camera import pixel_rays
from .stereo import Convergence, RectifyResult, auto_convergence, calib_margin_px


class DriftTracker:
    def __init__(self, K: np.ndarray, angle_tol_deg: float = 0.3, k: int = 4, min_disp_px: float = 0.3,
                 max_range_m: float = 30000.0, refresh_frac: float = 0.5, max_points: int = 20000,
                 ref_window_s: float = 2.0, rebase_frac: float = 0.1):
        self.K = K
        self.tol = 2.0 * np.sin(np.radians(angle_tol_deg) / 2.0)  # chord length on the unit sphere
        self.k = k
        self.min_disp = min_disp_px
        self.max_range = max_range_m
        self.refresh_frac = refresh_frac
        self.max_points = max_points
        self.ref_window_s = ref_window_s
        # Re-anchor on the calibration once the baseline has changed by this fraction since the
        # reference. Depths triangulated at one baseline and reused at a much narrower one build
        # up a yaw bias (SITL, 100 -> 50 m toward a slope: 0.8 deg); the calibration alone holds
        # far better over the minutes involved. 0 = never.
        self.rebase_frac = rebase_frac
        self.reset()

    def reset(self) -> None:
        self.cloud = np.zeros((0, 3))
        self.t0: float | None = None
        self.ref_baseline: float | None = None
        self.yaw_deg = 0.0          # current right-vs-left yaw estimate (camera y axis)

    @property
    def has_reference(self) -> bool:
        return len(self.cloud) > 0

    # ------------------------------------------------------------------ cloud
    def add_points(self, rect: RectifyResult, conv: Convergence, R_left: np.ndarray, pos_left: np.ndarray,
                   baseline_m: float) -> int:
        """Triangulate this frame's matches (using its final, yaw-corrected alignment)."""
        if len(rect.pts_l) == 0:
            return 0
        extra = conv.H @ np.linalg.inv(rect.H)        # yaw correction applied on top of rectification
        pr = cv2.perspectiveTransform(rect.pts_r_rect[None], extra)[0]
        d = rect.pts_l[:, 0] - pr[:, 0]
        ok = d > self.min_disp
        if ok.sum() == 0:
            return 0
        z = self.K[0, 0] * baseline_m / d[ok]          # depth along the optical axis
        rays = pixel_rays(self.K, R_left, rect.pts_l[ok, 0], rect.pts_l[ok, 1])
        t = z / (rays @ R_left[:, 2])
        keep = t < self.max_range
        pts = np.asarray(pos_left, float) + rays[keep] * t[keep, None]
        self.cloud = np.vstack([self.cloud, pts])[-self.max_points:]
        return int(keep.sum())

    def depth_fn(self, origin: np.ndarray, rays: np.ndarray) -> np.ndarray:
        """Range along each ray to the cloud (median of nearby points), NaN where none."""
        out = np.full(len(rays), np.nan)
        if not self.has_reference:
            return out
        v = self.cloud - origin
        rng = np.linalg.norm(v, axis=1)
        tree = cKDTree(v / rng[:, None])
        dist, idx = tree.query(rays, k=self.k, distance_upper_bound=self.tol)
        dist, idx = dist.reshape(len(rays), -1), idx.reshape(len(rays), -1)
        found = np.isfinite(dist)
        r = np.where(found, rng[np.minimum(idx, len(rng) - 1)], np.nan)
        has = found.any(axis=1)
        out[has] = np.nanmedian(r[has], axis=1)
        return out

    # ------------------------------------------------------------------ per frame
    def step(self, rect: RectifyResult, R_left: np.ndarray, pos_left: np.ndarray, baseline_m: float,
             t: float, min_used: int = 15) -> Convergence:
        """Convergence for one calibrated stereo frame at time t. The rectifier must have run
        with its yaw held at self.yaw_deg."""
        K = self.K
        if (self.rebase_frac > 0 and self.ref_baseline is not None
                and abs(baseline_m / self.ref_baseline - 1.0) > self.rebase_frac):
            self.reset()
        if self.t0 is None:
            self.t0 = t
            self.ref_baseline = baseline_m
        if t - self.t0 < self.ref_window_s or not self.has_reference:
            # Reference window: trust the calibration and collect the cloud.
            self.yaw_deg = 0.0
            calibrated = auto_convergence(rect, K, R_left, pos_left, baseline_m, None, known_rel_yaw_deg=0.0,
                                          inf_margin_px=calib_margin_px(K))
            if rect.ok:
                self.add_points(rect, calibrated, R_left, pos_left, baseline_m)
            return calibrated
        if rect.inliers < 10:
            return Convergence(rect.H, 0.0, 0.0, "none")
        # The cloud inherits the calibration residual at the reference moment (the tracker holds
        # that alignment, it can't improve on it), so keep the calibrated infinity margin.
        conv = auto_convergence(rect, K, R_left, pos_left, baseline_m, self.depth_fn,
                                inf_margin_px=calib_margin_px(K), baseline_rel_err=0.01, min_used=min_used)
        if conv.method != "dem":
            # Not enough of the view is in the cloud: hold the last yaw estimate.
            return auto_convergence(rect, K, R_left, pos_left, baseline_m, None, known_rel_yaw_deg=self.yaw_deg,
                                    inf_margin_px=calib_margin_px(K))
        conv.method = "tracked"
        if rect.ok:
            self.yaw_deg = float(rect.angles_deg[1] + conv.yaw_corr_deg)
        conv.yaw_corr_deg = self.yaw_deg
        if rect.ok and conv.n_used < self.refresh_frac * rect.inliers:
            self.add_points(rect, conv, R_left, pos_left, baseline_m)
        return conv
