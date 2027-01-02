"""Baseline cap from the view (R4).

A long baseline is only useful while most of the view is far away. Each pixel at depth Z
stays fusable up to a baseline of about

    B_i = Z * (comfort limit, in camera radians)

so the largest baseline that leaves at most a fraction `f` of the frame needing the ground
mask is the f-quantile of B_i. With disparities d_i measured at baseline B_meas (as dense
stereo matching gives them), B_i = lim_px * B_meas / d_i: no depth, terrain data or height
above ground needed, and the cap doesn't depend on the current baseline (no feedback loop).

On hardware the disparities come from the stereo mask's dense matching. In the sim,
`ViewSensor` produces the same measurement by ray-casting a coarse pixel grid.
"""
from __future__ import annotations

import numpy as np

from .camera import intrinsics, pixel_rays, project
from .config import ComfortConfig


def lim_px(comfort: ComfortConfig, width: int) -> float:
    """Comfort limit as a disparity in pixels of an image `width` wide shown across the display."""
    return comfort.max_crossed_disparity_deg / (comfort.display_hfov_deg / width)


def baseline_cap(disp_px: np.ndarray, b_meas: float, width: int, comfort: ComfortConfig,
                 masked_frac: float, min_disp_px: float = 0.5) -> float:
    """Largest baseline leaving at most `masked_frac` of the pixels beyond the comfort limit.

    disp_px: disparities (pixels of an image `width` wide, raw, no convergence shift) measured
    at baseline b_meas. NaN = no measurement (ignored); values below min_disp_px are treated as
    infinitely far (sky, distant mountains). Returns inf if the view doesn't limit the baseline.
    """
    d = np.asarray(disp_px, float).ravel()
    d = d[np.isfinite(d)]
    if d.size == 0:
        return float("inf")
    b_i = np.where(d > min_disp_px, lim_px(comfort, width) * b_meas / np.maximum(d, 1e-9), np.inf)
    return float(np.quantile(b_i, masked_frac, method="lower"))



def baseline_cap_masked(disp_px: np.ndarray, b_meas: float, width: int, comfort: ComfortConfig,
                        masked_frac: float, beyond_frac: float) -> float:
    """baseline_cap for disparities from the stereo mask (stereo.stereo_mask's "cap_disp").

    There, pixels beyond the limit often carry only a lower bound ("at least at the limit"),
    so once more than masked_frac of the frame is beyond it, the plain quantile sits at
    b_meas and never narrows. beyond_frac is the fraction beyond the limit at b_meas; when it
    is over masked_frac and the quantile says "no narrower", step down in proportion
    (at most to 95%), to be re-measured at the new baseline.
    """
    cap = baseline_cap(disp_px, b_meas, width, comfort, masked_frac)
    if beyond_frac > masked_frac and cap >= 0.98 * b_meas:
        cap = b_meas * min(0.95, masked_frac / beyond_frac)
    return cap


class ViewSensor:
    """Sim stand-in for the disparities the stereo matcher measures.

    Casts a coarse grid of rays from the left camera, projects the hits into the right camera
    (with the left camera's orientation: the pair is rectified) and adds matching noise.
    """

    def __init__(self, terrain, hfov_deg: float, width: int, height: int, nx: int = 48, ny: int = 27,
                 noise_px: float = 0.3, seed: int = 21, max_range_m: float = 12000.0):
        self.terrain, self.width = terrain, width
        self.K = intrinsics(width, height, hfov_deg)
        self.u, self.v = np.meshgrid((np.arange(nx) + 0.5) * width / nx, (np.arange(ny) + 0.5) * height / ny)
        self.noise_px = noise_px
        # Beyond ~10 km a pixel allows more than twice the maximum baseline, so it can't bind
        # the cap: treat it as far (like sky) and save the ray-marching.
        self.max_range = max_range_m
        self.rng = np.random.default_rng(seed)

    def disparities(self, pos_l: np.ndarray, R: np.ndarray, pos_r: np.ndarray) -> np.ndarray:
        d = pixel_rays(self.K, R, self.u, self.v)
        t = self.terrain.raymarch(np.asarray(pos_l, float), d.reshape(-1, 3), t_max=self.max_range,
                                    min_step_frac=0.015).reshape(self.u.shape)
        fin = np.isfinite(t)
        P = pos_l + d * np.where(fin, t, 0.0)[..., None]
        ur, _, _ = project(P, np.asarray(pos_r, float), R, self.K)
        disp = np.where(fin, self.u - ur, 0.0)  # sky: zero disparity
        return disp + self.rng.normal(0.0, self.noise_px, disp.shape)
