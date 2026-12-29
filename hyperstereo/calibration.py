"""Yaw calibration by mutual sighting: measurement model and error budget.

Each drone carries a bright strobe next to its RTK antenna. During calibration the left
camera pans right and the right camera pans left, so each one sees the other drone's
strobe. The camera converts the strobe's pixel position into a world bearing using its
*estimated* attitude. RTK gives the true bearing between the drones, so

    yaw error = bearing from RTK positions - bearing computed from the image

Then the gimbal swings back and its yaw command is corrected by that error. Nothing here
needs terrain data or a trusted compass.

What limits the result:
  * strobe centroid noise, averaged over the detections in the dwell;
  * relative RTK position error and the unknown strobe-to-antenna offset, divided by B;
  * the gimbal's pan-angle-dependent yaw error (the error at 90 deg pan is not exactly
    the error at 0 deg pan, and calibration measures the former and applies it to the latter);
  * heading-reference drift between calibrations.
"""
from __future__ import annotations

import math

import numpy as np

from .camera import cam_rotation
from .config import SimConfig


def bearing_deg(frm: np.ndarray, to: np.ndarray) -> float:
    """Compass bearing (deg, clockwise from north) of `to` as seen from `frm` (NEU)."""
    d = np.asarray(to, float) - np.asarray(frm, float)
    return math.degrees(math.atan2(d[1], d[0])) % 360.0


def strobe_offset(cfg: SimConfig, rng: np.random.Generator) -> np.ndarray:
    """Per-unit strobe position relative to the GPS antenna that the system doesn't know
    about, in body axes (forward, right, up)."""
    return rng.normal(0.0, cfg.beacon_offset_sigma_m, 3)


def body_to_world(v_body: np.ndarray, yaw_deg: float) -> np.ndarray:
    y = math.radians(yaw_deg)
    f = np.array([math.cos(y), math.sin(y), 0.0])
    r = np.array([-math.sin(y), math.cos(y), 0.0])
    return v_body[0] * f + v_body[1] * r + np.array([0.0, 0.0, v_body[2]])


def measure_strobe_bearing(cam_pos: np.ndarray, cam_true_ypr, cam_est_ypr, strobe_pos: np.ndarray,
                           cfg: SimConfig, rng: np.random.Generator) -> float | None:
    """World bearing of the strobe as the camera would report it, or None if out of view.

    The strobe lands on the image according to the camera's *true* attitude, and is
    turned back into a world bearing with the attitude the system *believes*.
    """
    R_true = cam_rotation(*cam_true_ypr)
    pc = (np.asarray(strobe_pos, float) - np.asarray(cam_pos, float)) @ R_true
    if pc[2] <= 0.0:
        return None
    ax = math.degrees(math.atan2(pc[0], pc[2]))
    ay = math.degrees(math.atan2(pc[1], pc[2]))
    if math.hypot(ax, ay) > cfg.beacon_fov_deg / 2.0:
        return None
    ax += rng.normal(0.0, cfg.beacon_centroid_sigma_deg)
    ay += rng.normal(0.0, cfg.beacon_centroid_sigma_deg)
    ray = cam_rotation(*cam_est_ypr) @ np.array([math.tan(math.radians(ax)), math.tan(math.radians(ay)), 1.0])
    return math.degrees(math.atan2(ray[1], ray[0])) % 360.0


def calibration_residual(baseline_m: float, rng: np.random.Generator, cfg: SimConfig | None = None,
                         rel_pos_sigma_m: float = 0.028, dwell_s: float = 1.0,
                         age_s: float = 0.0) -> float:
    """One draw of a camera's yaw error left after calibration (deg), from the same error
    sources the flight simulator models. Used by the static comfort sweep.

    rel_pos_sigma_m: per-axis error of the RTK vector between the drones
    (0.028 = two independent 2 cm fixes).
    age_s: time since calibration, for heading-reference drift.
    """
    cfg = cfg or SimConfig()
    n = max(1, int(cfg.beacon_rate_hz * dwell_s))
    lateral = rng.normal(0.0, math.hypot(rel_pos_sigma_m, cfg.beacon_offset_sigma_m))
    centroid = rng.normal(0.0, math.hypot(cfg.beacon_centroid_sigma_deg, cfg.gimbal_jitter_deg) / math.sqrt(n))
    encoder = rng.normal(0.0, cfg.gimbal_encoder_sigma_deg)
    a = math.exp(-age_s / cfg.compass_drift_tau_s)
    drift = rng.normal(0.0, cfg.compass_drift_sigma_deg * math.sqrt(2.0 * (1.0 - a)))
    return math.degrees(lateral / baseline_m) + centroid + encoder + drift


def residual_sigma_deg(baseline_m: float, cfg: SimConfig | None = None, rel_pos_sigma_m: float = 0.028,
                       dwell_s: float = 1.0, age_s: float = 0.0) -> dict[str, float]:
    """1-sigma error budget per camera (deg) for calibration_residual's terms."""
    cfg = cfg or SimConfig()
    n = max(1, int(cfg.beacon_rate_hz * dwell_s))
    a = math.exp(-age_s / cfg.compass_drift_tau_s)
    terms = {
        "rtk_and_strobe_offset": math.degrees(math.hypot(rel_pos_sigma_m, cfg.beacon_offset_sigma_m) / baseline_m),
        "centroid_and_jitter": math.hypot(cfg.beacon_centroid_sigma_deg, cfg.gimbal_jitter_deg) / math.sqrt(n),
        "gimbal_pan_transfer": cfg.gimbal_encoder_sigma_deg,
        "heading_drift": cfg.compass_drift_sigma_deg * math.sqrt(2.0 * (1.0 - a)),
    }
    terms["total"] = math.sqrt(sum(v * v for v in terms.values()))
    return terms
