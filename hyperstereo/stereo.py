"""Stereo pipeline prototype: rectification, convergence, ground mask, SBS composition,
and ground-truth comfort metrics.

Design notes (things the Phase 0 sim is meant to validate):

* The rectifier estimates the relative camera rotation from image features alone,
  fitting only the *vertical* residuals. Horizontal offsets are a mix of true parallax
  and yaw mismatch, which can't be told apart, so yaw error is absorbed by
  auto-convergence instead.
* In an HMD, zero disparity means optical infinity. Auto-convergence therefore places
  the farthest matched features just in front of infinity, so a compass/gimbal yaw
  mismatch can never make the eyes diverge.
* The ground mask is computed from camera attitude + altitude assuming flat ground
  (it needs no depth sensing, so it works on real hardware). Ground-truth metrics then
  report how much uncomfortable parallax still gets through (hills, etc.).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from .camera import cam_rotation, pixel_grid, pixel_rays, project
from .config import ComfortConfig


# ---------------------------------------------------------------------- rotation helpers
def small_rotation(a: float, b: float, c: float) -> np.ndarray:
    """Rotation by angles (rad) about camera x (pitch), y (yaw), z (roll)."""
    return cv2.Rodrigues(np.array([a, b, c], float))[0]


@dataclass
class RectifyResult:
    ok: bool
    H: np.ndarray                     # 3x3 homography applied to the right image
    angles_deg: np.ndarray            # estimated (pitch, yaw, roll) of right relative to left
    inliers: int
    resid_vert_px: float              # median |vertical residual| of inliers after the fit
    pts_l: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    pts_r_rect: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))


def to_gray(img: np.ndarray) -> np.ndarray:
    """uint8 grayscale from a float RGB image in 0..1, a uint8 RGB image, or uint8 gray."""
    if img.dtype != np.uint8:
        img = (np.clip(img, 0, 1) * 255).astype(np.uint8)
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)


class FeatureRectifier:
    """Estimates right-vs-left camera rotation from ORB matches (vertical residuals only)."""

    def __init__(self, K: np.ndarray, min_inliers: int = 40, max_resid_px: float = 1.0,
                 smoothing: float = 0.5, max_angle_deg: float = 5.0, nfeatures: int = 1500):
        self.K = K
        self.Kinv = np.linalg.inv(K)
        self.orb = cv2.ORB_create(nfeatures=nfeatures, fastThreshold=10)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.min_inliers = min_inliers
        self.max_resid_px = max_resid_px
        self.smoothing = smoothing
        # Gimbals hold each camera within a couple of degrees, so a larger fitted angle is a
        # degenerate fit (yaw is weakly constrained by vertical residuals), not a real pose.
        self.max_angle = np.radians(max_angle_deg)
        self.prev: np.ndarray | None = None
        self.rng = np.random.default_rng(0)

    def _norm(self, pts):
        return (pts - self.K[[0, 1], [2, 2]]) / self.K[0, 0]

    def _solve_lin(self, xl, yl, xr, yr, yaw=None):
        # dy = y_l - y_r ~= -a(1+y^2) + b*x*y + c*x  (small-angle, right-camera coordinates)
        if yaw is not None:  # yaw known (calibrated): fit pitch and roll only
            A = np.column_stack([-(1 + yr ** 2), xr])
            sol, *_ = np.linalg.lstsq(A, yl - yr - yaw * xr * yr, rcond=None)
            return np.array([sol[0], yaw, sol[1]])
        A = np.column_stack([-(1 + yr ** 2), xr * yr, xr])
        sol, *_ = np.linalg.lstsq(A, yl - yr, rcond=None)
        return sol

    def _vert_resid(self, ang, nl, nr):
        R = small_rotation(*ang)
        r = np.column_stack([nr, np.ones(len(nr))]) @ R.T
        return nl[:, 1] - r[:, 1] / r[:, 2], r[:, 0] / r[:, 2]

    def estimate(self, img_l: np.ndarray, img_r: np.ndarray, yaw_deg: float | None = None) -> RectifyResult:
        """yaw_deg: right-vs-left yaw if known independently (e.g. 0 after mutual-sighting
        calibration). It's held fixed instead of being fitted, since vertical residuals
        barely constrain it."""
        yaw = None if yaw_deg is None else float(np.radians(yaw_deg))
        gl, gr = to_gray(img_l), to_gray(img_r)
        kl, dl = self.orb.detectAndCompute(gl, None)
        kr, dr = self.orb.detectAndCompute(gr, None)
        fail = RectifyResult(False, np.eye(3), np.zeros(3), 0, np.inf)
        if dl is None or dr is None or len(kl) < 10 or len(kr) < 10:
            return fail
        m = self.matcher.match(dl, dr)
        if len(m) < 10:
            return fail
        pl = np.array([kl[x.queryIdx].pt for x in m])
        pr = np.array([kr[x.trainIdx].pt for x in m])
        nl, nr = self._norm(pl), self._norm(pr)
        tol = self.max_resid_px * 1.5 / self.K[0, 0]
        best, best_in = None, None
        for _ in range(200):
            s = self.rng.choice(len(m), 3, replace=False)
            ang = self._solve_lin(nl[s, 0], nl[s, 1], nr[s, 0], nr[s, 1], yaw)
            if np.abs(ang).max() > self.max_angle:
                continue
            res, xr = self._vert_resid(ang, nl, nr)
            inl = (np.abs(res) < tol) & (nl[:, 0] - xr > -0.02)  # disallow strongly divergent matches
            if best_in is None or inl.sum() > best_in.sum():
                best, best_in = ang, inl
        if best is None:
            return fail
        ang = best
        for _ in range(3):  # refine on inliers, then re-select
            d = self._solve_lin(*nl[best_in].T, *self._apply(ang, nr[best_in]).T, None if yaw is None else 0.0)
            ang = ang + d
            res, xr = self._vert_resid(ang, nl, nr)
            best_in = (np.abs(res) < tol) & (nl[:, 0] - xr > -0.02)
        n_in = int(best_in.sum())
        resid_px = float(np.median(np.abs(res[best_in])) * self.K[0, 0]) if n_in else np.inf
        ok = n_in >= self.min_inliers and resid_px <= self.max_resid_px and np.abs(ang).max() <= self.max_angle
        if ok and self.prev is not None:
            ang = self.smoothing * self.prev + (1 - self.smoothing) * ang
            if yaw is not None:
                ang[1] = yaw
        if ok:
            self.prev = ang
        elif self.prev is not None:
            ang = self.prev
        H = self.K @ small_rotation(*ang) @ self.Kinv
        pr_rect = cv2.perspectiveTransform(pr[best_in][None], H)[0] if n_in else np.zeros((0, 2))
        return RectifyResult(ok, H, np.degrees(ang), n_in, resid_px, pl[best_in], pr_rect)

    def _apply(self, ang, nr):
        r = np.column_stack([nr, np.ones(len(nr))]) @ small_rotation(*ang).T
        return r[:, :2] / r[:, 2:3]

    def reset(self):
        self.prev = None


def oracle_homography(K, R_l, R_r) -> np.ndarray:
    """Rotation-only rectification from true poses: maps right pixels into a camera
    with the left camera's orientation."""
    return K @ R_l.T @ R_r @ np.linalg.inv(K)


# ---------------------------------------------------------------------- convergence & mask
@dataclass
class Convergence:
    H: np.ndarray          # final homography for the right image (rectification + yaw correction)
    shift_px: float        # residual uniform shift; displayed disparity = d - shift
    yaw_corr_deg: float
    method: str            # "calibrated", "dem", "percentile" or "none"
    n_used: int = 0


def auto_convergence(rect: RectifyResult, K: np.ndarray, R_left_est: np.ndarray, pos_left_est: np.ndarray,
                     baseline_m: float, depth_fn=None, inf_margin_px: float = 1.0,
                     feat_margin_px: float = 0.5, pct: float = 3.0, baseline_rel_err: float = 0.04,
                     min_used: int = 15, known_rel_yaw_deg: float | None = None) -> Convergence:
    """Fix the horizontal alignment so optical infinity lands just in front of zero
    disparity, so the eyes never diverge.

    Yaw mismatch between the cameras adds an offset to every disparity, and matching
    alone can't separate it from parallax. A terrain elevation model (DEM) plus the
    GPS pose predicts each feature's distance, so (observed - predicted) disparity
    estimates the yaw error. Distant features are weighted up because their prediction
    barely depends on baseline (GPS) error. The correction is applied as a true yaw
    rotation, not a pixel shift, so it's exact across the whole field of view. Finally the
    shift is clamped so that no matched feature is pushed into divergence.

    known_rel_yaw_deg: yaw of the right camera relative to the left, about the camera's
    y axis, when it's known independently (mutual-sighting calibration; 0 once the gimbals
    have been corrected). The rectifier's own yaw estimate is weak (it fits vertical
    residuals only), so it's replaced by the known value and no terrain data is needed.
    """
    if rect.inliers < 10:
        return Convergence(rect.H, 0.0, 0.0, "none")
    method, n_used, yaw = "percentile", 0, 0.0
    if known_rel_yaw_deg is not None:
        yaw = float(np.radians(known_rel_yaw_deg - rect.angles_deg[1]))
        method, n_used = "calibrated", rect.inliers
    elif depth_fn is not None:
        d = rect.pts_l[:, 0] - rect.pts_r_rect[:, 0]
        rays = pixel_rays(K, R_left_est, rect.pts_l[:, 0], rect.pts_l[:, 1])
        t = depth_fn(np.asarray(pos_left_est, float), rays)
        zc = t * (rays @ R_left_est[:, 2])
        sel = np.isfinite(zc) & (zc > 50.0)
        if sel.sum() >= min_used:
            pred = K[0, 0] * baseline_m / zc[sel]
            resid = d[sel] - pred
            w = 1.0 / (0.5 + baseline_rel_err * pred) ** 2
            order = np.argsort(resid)
            cw = np.cumsum(w[order])
            offset = float(resid[order][np.searchsorted(cw, cw[-1] / 2)])  # weighted median
            yaw = float(np.arctan2(offset, K[0, 0]))
            method, n_used = "dem", int(sel.sum())
    H = K @ small_rotation(0.0, yaw, 0.0) @ np.linalg.inv(K) @ rect.H
    pr = rect.pts_r_rect
    if len(pr):
        pr = cv2.perspectiveTransform(pr[None], K @ small_rotation(0.0, yaw, 0.0) @ np.linalg.inv(K))[0]
    d = rect.pts_l[:, 0] - pr[:, 0]
    cap = float(np.percentile(d, pct) - feat_margin_px)
    shift = min(-inf_margin_px, cap) if method in ("dem", "calibrated") else cap
    return Convergence(H, shift, float(np.degrees(yaw)), method, n_used)


CALIB_MARGIN_DEG = 0.25


def calib_margin_px(K: np.ndarray, margin_deg: float = CALIB_MARGIN_DEG) -> float:
    """Infinity margin for calibrated convergence. Calibration fixes the *static* yaw
    between the cameras, but not frame-to-frame gimbal jitter or heading drift since the
    last calibration (together about 0.1 deg, 1 sigma, between the two cameras), so
    infinity is placed this far in front of zero disparity."""
    return float(K[0, 0] * np.tan(np.radians(margin_deg)))


def make_dem_depth_fn(terrain, blur_cells: float = 2.0, noise_m: float = 5.0, seed: int = 11):
    """Depth predictor from a degraded copy of the terrain, emulating a 30 m public DEM."""
    from scipy.ndimage import gaussian_filter
    from dataclasses import replace as _replace
    rng = np.random.default_rng(seed)
    h = gaussian_filter(terrain.heights, blur_cells) + gaussian_filter(
        rng.normal(0, noise_m * 3, terrain.heights.shape), 1.5)
    dem = _replace(terrain, heights=h)

    def depth_fn(origin, rays):
        return dem.raymarch(origin, rays)
    return depth_fn


def ground_mask(K, width, height, cam_yaw, cam_pitch, cam_roll, agl_m, baseline_m,
                comfort: ComfortConfig, soft_deg: float = 1.0, step: int = 1) -> np.ndarray:
    """0..1 mask of pixels whose *flat-ground* parallax would exceed the comfort limit."""
    return ground_mask_R(K, width, height, cam_rotation(cam_yaw, cam_pitch, cam_roll), agl_m, baseline_m,
                         comfort, soft_deg, step)


def ground_mask_R(K, width, height, R, agl_m, baseline_m, comfort: ComfortConfig, soft_deg: float = 1.0,
                  step: int = 1) -> np.ndarray:
    """ground_mask for a camera given by its rotation matrix (columns = camera axes in world)."""
    u, v = pixel_grid(width, height, step)
    d = pixel_rays(K, R, u, v)
    elev = np.degrees(np.arcsin(np.clip(d[..., 2], -1, 1)))     # negative = below horizon
    mag = comfort.display_hfov_deg / np.degrees(2 * np.arctan(width / (2 * K[0, 0])))
    max_rad = np.radians(comfort.max_crossed_disparity_deg) / mag
    z_min = baseline_m / max_rad
    e_lim = -np.degrees(np.arctan2(max(agl_m, 1.0), z_min))
    return np.clip((e_lim - elev) / soft_deg + 0.5, 0.0, 1.0)


def ground_disparity(K, width, height, R, agl_m, baseline_m) -> np.ndarray:
    """Disparity (px) each pixel would have if the ground were flat, agl_m below the camera;
    0 at and above the horizon."""
    u, v = pixel_grid(width, height, 1)
    d = pixel_rays(K, R, u, v)
    down = np.maximum(-d[..., 2], 1e-9)
    z = (max(agl_m, 1.0) / down) * (d @ R[:, 2])           # depth along the optical axis
    return np.where(d[..., 2] < 0, K[0, 0] * baseline_m / np.maximum(z, 1e-6), 0.0)


def stereo_mask(img_l: np.ndarray, img_r: np.ndarray, H: np.ndarray, shift_px: float, K: np.ndarray,
                comfort: ComfortConfig, fallback: np.ndarray, margin_deg: float = 0.15, grow_px: int = 4,
                num_disp: int = 96, soft_px: float = 3.0, min_texture: float = 2.0,
                rect: RectifyResult | None = None,
                ground_disp: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray, dict]:
    """Mask from the stereo pair's own disparity, with no terrain data and no flat-ground
    assumption.

    The right image is aligned with the final convergence (H), so epipolar lines are
    horizontal and semi-global matching gives a dense disparity. A pixel is masked where
    its *displayed* disparity (d - shift) exceeds the comfort limit minus margin_deg.
    Textured pixels with no valid match, in solid areas, are treated as nearer than the search
    range and masked. Other pixels with no valid match (low texture such as sky, or the
    warp's empty border) take the flat-ground mask instead (`fallback`). In the left border,
    where the full disparity range can't be searched (and in a thin right border), a row is
    masked if at least 30% of the next 64 measured columns are masked in that row, combined
    with the fallback.

    Two geometric rules cover what dense matching can't (disparities far beyond its search
    range when flying low over a rise):
      * Each column is downward-closed. For a camera above terrain (a heightfield) and
        little roll, moving down an image column always hits nearer ground, so disparity
        never decreases. Once a pixel needs masking, everything below it does too. Only a
        masked run of at least 9 rows starts this, so isolated false matches don't spread.
      * Sparse feature matches from the rectifier (`rect`) have no disparity range limit.
        Any whose displayed disparity exceeds the limit seeds the mask.

    Returns (mask_left, mask_right, stats). mask_right is in the aligned right image's
    coordinates: the left mask moved by the disparity at the mask boundary.
    """
    h, w = img_l.shape[:2]
    rr = cv2.warpPerspective(img_r, H, (w, h), borderMode=cv2.BORDER_CONSTANT)
    gl, gr = to_gray(img_l), to_gray(rr)
    bs, mind = 5, -16
    sgbm = cv2.StereoSGBM_create(minDisparity=mind, numDisparities=num_disp, blockSize=bs,
                                 P1=8 * bs * bs, P2=32 * bs * bs, disp12MaxDiff=1, uniquenessRatio=10,
                                 speckleWindowSize=60, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    disp = sgbm.compute(gl, gr).astype(np.float32) / 16.0
    # Matching uses horizontal detail only: a smooth vertical gradient (sky) matches falsely.
    texture = cv2.blur(np.abs(cv2.Sobel(gl.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3)), (7, 7)) / 4.0
    # The aligned right image has empty borders where the warp shifted it: no match there.
    cover = cv2.warpPerspective(np.ones((h, w), np.uint8), H, (w, h), borderMode=cv2.BORDER_CONSTANT)
    cover = cv2.erode(cover, np.ones((bs + 4, bs + 4), np.uint8))
    covered = np.zeros_like(cover, bool)
    for d in (0, num_disp // 2, num_disp - 1 + mind):      # the match may come from up to num_disp left
        covered |= shift_h(cover.astype(np.float32), d) > 0.5
    textured = (texture >= min_texture) & covered
    valid = (disp >= mind) & textured
    # Textured ground that still found no match is most likely nearer than the search range
    # (far terrain matches easily). Treat it as near, but only where it forms solid areas.
    unmatched = textured & ~(disp >= mind)
    unmatched = cv2.morphologyEx(unmatched.astype(np.uint8), cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)) > 0
    edge = num_disp + mind                              # left border: no full search range
    redge = 16                                          # SGBM 3-way leaves the right border unmatched
    valid[:, :edge] = False
    valid[:, w - redge:] = False
    unmatched[:, :edge] = False
    unmatched[:, w - redge:] = False
    deg_per_px = comfort.display_hfov_deg / w
    lim_px = (comfort.max_crossed_disparity_deg - margin_deg) / deg_per_px
    measured = (disp - shift_px) > lim_px
    flat = fallback > 0.5
    # Looking up a column of terrain, things only get farther. So an unmatched patch with a
    # solid run of comfortable (far) matches below it can't be near: it's an occlusion or a
    # skyline, not out-of-range ground.
    far = cv2.medianBlur((valid & ~measured).astype(np.uint8) * 255, 5) > 127
    far_run = cv2.erode(far.astype(np.uint8), np.ones((15, 1), np.uint8), anchor=(0, 0),
                        borderType=cv2.BORDER_CONSTANT) > 0
    far_below = np.flipud(np.maximum.accumulate(np.flipud(far_run), axis=0))
    unmatched &= ~far_below
    hard = np.where(valid, measured, flat | unmatched)
    # Image edges: a row is masked if it is masked anywhere in the next `win` measured columns
    # (the boundary can climb toward the edge), combined with the flat-ground mask.
    win = 64
    hard = (cv2.medianBlur(hard.astype(np.uint8) * 255, 5) > 127)   # remove matching speckle
    hard[:, :edge] = (hard[:, edge:edge + win].mean(axis=1, keepdims=True) >= 0.3) | flat[:, :edge]
    hard[:, w - redge:] |= hard[:, w - redge - win:w - redge].mean(axis=1, keepdims=True) >= 0.3
    n_feat = 0
    if rect is not None and len(rect.pts_l):
        extra = H @ np.linalg.inv(rect.H)
        pr = cv2.perspectiveTransform(rect.pts_r_rect[None], extra)[0]
        fd = rect.pts_l[:, 0] - pr[:, 0] - shift_px
        sel = fd > lim_px
        n_feat = int(sel.sum())
        for x, y in rect.pts_l[sel]:
            xi, yi = int(round(x)), int(round(y))
            hard[max(0, yi - 2):yi + 9, max(0, xi - 6):xi + 7] = True   # downward is implied anyway
    # Downward-closed columns, seeded only by masked runs at least `run` rows tall so a
    # stray false match can't mask everything below it.
    run = 9
    seed = cv2.erode(hard.astype(np.uint8), np.ones((run, 1), np.uint8), anchor=(0, 0),
                     borderType=cv2.BORDER_REPLICATE) > 0
    hard = hard | np.maximum.accumulate(seed, axis=0)
    final_hard = hard.copy()
    hard = hard.astype(np.uint8)
    if grow_px > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * grow_px + 1, 2 * grow_px + 1))
        hard = cv2.dilate(hard.astype(np.uint8), k) > 0
    m = hard.astype(np.float32)
    if soft_px > 0:
        m = cv2.GaussianBlur(m, (0, 0), soft_px)
    mr = shift_h(m, -(lim_px + shift_px))
    # Disparity sample for the baseline cap (viewcap.baseline_cap), on every 4th pixel of the
    # fully searched columns. Pixels the finished mask covers are beyond the limit at this
    # baseline; their match is often false (ground nearer than the search range aliases to
    # ~20 px; a quarter of matched pixels at B = 200 m near hills), so they take the larger of
    # the match, the flat-ground disparity (`ground_disp`, if given) and the limit. Other pixels
    # keep their match, or count as far (0).
    sub = (slice(None, None, 4), slice(edge, w - redge, 4))
    at_lim = lim_px + margin_deg / deg_per_px + shift_px
    meas = np.where(valid, disp, 0.0)
    near = np.maximum(meas, at_lim)
    if ground_disp is not None:
        near = np.maximum(near, ground_disp + shift_px)
    cap = np.where(final_hard, near, meas)
    stats = {"valid_frac": float(valid.mean()), "fallback_frac": float((~valid & (fallback > 0.5)).mean()),
             "unmatched_frac": float(unmatched.mean()),
             "near_features": n_feat, "cap_disp": cap[sub].ravel(),
             "beyond_frac": float(final_hard[sub].mean())}
    return m, mr, stats


def apply_mask(img: np.ndarray, mask: np.ndarray) -> np.ndarray:
    blur = cv2.GaussianBlur(img, (0, 0), 6)
    gray = blur.mean(axis=2, keepdims=True)
    dim = 0.25 * gray + 0.15 * blur
    m = mask[..., None]
    return img * (1 - m) + dim * m


def shift_h(img: np.ndarray, dx: float) -> np.ndarray:
    M = np.float32([[1, 0, dx], [0, 1, 0]])
    return cv2.warpAffine(img, M, (img.shape[1], img.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def compose_sbs(img_l, img_r, H, shift_px, mask_l, mask_r, alpha, mono_source="L"):
    """Build the side-by-side frame shown in the headset."""
    w, h = img_l.shape[1], img_l.shape[0]
    right = cv2.warpPerspective(img_r, H, (w, h), borderMode=cv2.BORDER_REPLICATE)
    left = shift_h(apply_mask(img_l, mask_l), -shift_px / 2)
    right = shift_h(apply_mask(right, mask_r), +shift_px / 2)
    if alpha < 1.0:
        mono = img_l if mono_source == "L" else img_r  # 2D view: unmasked, zero disparity
        left = alpha * left + (1 - alpha) * mono
        right = alpha * right + (1 - alpha) * mono
    return np.hstack([left, right])


# ---------------------------------------------------------------------- ground-truth metrics
@dataclass
class ComfortMetrics:
    vert_p95_deg: float              # |vertical disparity| 95th percentile (after rectification)
    divergent_frac: float            # fraction of pixels displayed beyond infinity
    max_divergence_deg: float
    crossed_p99_deg: float           # displayed crossed disparity, unmasked pixels
    violation_frac: float            # unmasked pixels exceeding the crossed-disparity limit
    masked_frac: float
    raw_vert_p95_deg: float          # before rectification, for reference
    needed_frac: float = 0.0         # oracle: pixels whose true displayed disparity exceeds the limit
    overmask_frac: float = 0.0       # masked but comfortable (wasted view), fraction of the frame
    missed_frac: float = 0.0         # needed but not masked, fraction of the frame

    def as_dict(self):
        return {k: round(float(v), 4) for k, v in self.__dict__.items()}


def true_disparity(K, width, height, pos_l, R_l, pos_r, R_r, range_l, H, shift_px, step=4):
    """Per-pixel displayed (dx, dy) in pixels for the left image, using ground truth.

    Pixels at infinity (sky) are projected as directions.
    """
    u, v = pixel_grid(width, height, step)
    rng = range_l[::step, ::step]
    d = pixel_rays(K, R_l, u, v)
    finite = np.isfinite(rng)
    P = pos_l + d * np.where(finite, rng, 0.0)[..., None]
    ur, vr, _ = project(P, pos_r, R_r, K)
    ui, vi, _ = project(d, pos_r, R_r, K, at_infinity=True)
    ur = np.where(finite, ur, ui)
    vr = np.where(finite, vr, vi)
    raw_dy = v - vr
    q = np.stack([ur, vr, np.ones_like(ur)], -1) @ H.T
    ur2, vr2 = q[..., 0] / q[..., 2], q[..., 1] / q[..., 2]
    dx = (u - shift_px / 2) - (ur2 + shift_px / 2)
    dy = v - vr2
    return dx, dy, raw_dy


def comfort_metrics(K, width, height, poses, ranges, H, shift_px, mask_l, comfort: ComfortConfig,
                    step=4) -> ComfortMetrics:
    (pos_l, R_l), (pos_r, R_r) = poses
    dx, dy, raw_dy = true_disparity(K, width, height, pos_l, R_l, pos_r, R_r, ranges[0], H, shift_px, step)
    deg_per_px = comfort.display_hfov_deg / width
    dxd, dyd = dx * deg_per_px, np.abs(dy) * deg_per_px
    m = mask_l[::step, ::step] if mask_l.shape != dx.shape else mask_l
    visible = m < 0.5
    lim = comfort.max_crossed_disparity_deg
    vis_dx = dxd[visible] if visible.any() else np.array([0.0])
    needed = dxd > lim
    return ComfortMetrics(
        vert_p95_deg=float(np.percentile(dyd[visible], 95)) if visible.any() else 0.0,
        divergent_frac=float((vis_dx < -0.05).mean()),
        max_divergence_deg=float(max(0.0, -vis_dx.min())),
        crossed_p99_deg=float(np.percentile(vis_dx, 99)),
        violation_frac=float((vis_dx > lim).mean()),
        masked_frac=float(1 - visible.mean()),
        raw_vert_p95_deg=float(np.percentile(np.abs(raw_dy) * deg_per_px, 95)),
        needed_frac=float(needed.mean()),
        overmask_frac=float((~visible & ~needed).mean()),
        missed_frac=float((visible & needed).mean()),
    )
