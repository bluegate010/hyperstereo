import numpy as np
import pytest

from hyperstereo.camera import cam_rotation, intrinsics, pixel_rays, project
from hyperstereo.config import ComfortConfig
from hyperstereo.geometry import forward_vec, right_vec
from hyperstereo.stereo import (FeatureRectifier, auto_convergence, calib_margin_px, comfort_metrics, ground_mask,
                                make_dem_depth_fn)
from hyperstereo.terrain import Terrain

W, H = 480, 270
K = intrinsics(W, H, 60.0)


@pytest.fixture(scope="module")
def terrain():
    return Terrain.generate()


def test_camera_axes_and_projection_roundtrip():
    R = cam_rotation(90.0, -10.0, 0.0)
    assert np.allclose(R[:, 0], [-1, 0, 0], atol=1e-9)        # looking east: right is south
    assert R[2, 2] < 0                                          # pitched down
    d = pixel_rays(K, R, np.array([100.0]), np.array([50.0]))
    u, v, _ = project(np.array([5.0, 3.0, 2.0]) + d * 1000, np.array([5.0, 3.0, 2.0]), R, K)
    assert u[0] == pytest.approx(100.0) and v[0] == pytest.approx(50.0)


def test_comfort_limit_from_headset_model():
    c = ComfortConfig(focal_distance_m=2.0, comfort_diopters=0.5, ipd_m=0.063)
    assert c.max_crossed_disparity_deg == pytest.approx(np.degrees(0.063), rel=1e-6)  # near limit = 1 m


def test_ground_mask_covers_near_ground_only():
    m = ground_mask(K, W, H, 0.0, -3.0, 0.0, 100.0, 50.0, ComfortConfig())
    assert m[0].max() == 0.0 and m[-1].min() == 1.0


@pytest.mark.parametrize("B,dyaw,dpitch,droll", [(50, 1.5, 0.4, -0.5), (100, -2.5, -0.3, 0.4)])
def test_pipeline_removes_vertical_disparity_and_prevents_divergence(terrain, B, dyaw, dpitch, droll):
    c = ComfortConfig()
    yaw = 30.0
    ctr = np.array([0.0, 0.0, 100.0])
    pl, pr = ctr - right_vec(yaw) * B / 2, ctr + right_vec(yaw) * B / 2
    Rl, Rr = cam_rotation(yaw, -3, 0.1), cam_rotation(yaw + dyaw, -3 + dpitch, droll)
    il, rl = terrain.render(pl, Rl, K, W, H)
    ir, rr = terrain.render(pr, Rr, K, W, H)
    res = FeatureRectifier(K).estimate(il, ir)
    assert res.ok
    conv = auto_convergence(res, K, cam_rotation(yaw, -3, 0), pl + [0.8, -0.6, 0.2], B + 1.0,
                            make_dem_depth_fn(terrain))
    assert conv.method == "dem"
    m = ground_mask(K, W, H, yaw, -3, 0, 100, B, c)
    cm = comfort_metrics(K, W, H, ((pl, Rl), (pr, Rr)), (rl, rr), conv.H, conv.shift_px, m, c)
    assert cm.raw_vert_p95_deg > 0.3
    assert cm.vert_p95_deg < 0.1
    assert cm.max_divergence_deg < 0.05
    assert cm.violation_frac < 0.05


def test_rectifier_reports_no_lock_on_featureless_view(terrain):
    flat = np.full((H, W, 3), 0.5, np.float32)
    assert not FeatureRectifier(K).estimate(flat, flat).ok


@pytest.mark.parametrize("B,resid_yaw,dpitch,droll", [(50, 0.04, 0.4, -0.5), (200, -0.05, -0.3, 0.4)])
def test_calibrated_convergence_needs_no_terrain_data(terrain, B, resid_yaw, dpitch, droll):
    """After mutual-sighting calibration the cameras are parallel to a few hundredths of a
    degree, so convergence can trust that instead of predicting depth from a DEM."""
    c = ComfortConfig()
    yaw = 30.0
    ctr = np.array([0.0, 0.0, 100.0])
    pl, pr = ctr - right_vec(yaw) * B / 2, ctr + right_vec(yaw) * B / 2
    Rl, Rr = cam_rotation(yaw, -3, 0.1), cam_rotation(yaw + resid_yaw, -3 + dpitch, droll)
    il, rl = terrain.render(pl, Rl, K, W, H)
    ir, rr = terrain.render(pr, Rr, K, W, H)
    res = FeatureRectifier(K).estimate(il, ir, yaw_deg=0.0)
    assert res.ok and res.angles_deg[1] == 0.0
    conv = auto_convergence(res, K, cam_rotation(yaw, -3, 0), pl, B, depth_fn=None, known_rel_yaw_deg=0.0,
                            inf_margin_px=calib_margin_px(K))
    assert conv.method == "calibrated"
    m = ground_mask(K, W, H, yaw, -3, 0, 100, B, c)
    cm = comfort_metrics(K, W, H, ((pl, Rl), (pr, Rr)), (rl, rr), conv.H, conv.shift_px, m, c)
    assert cm.vert_p95_deg < 0.1
    assert cm.max_divergence_deg < 0.02


@pytest.mark.parametrize("B,drift", [(50, 0.3), (200, -0.35)])
def test_drift_tracker_recovers_heading_drift_after_moving(terrain, B, drift):
    """Reference cloud from calibrated frames; later the formation has moved 80 m forward
    and the right camera's heading has wandered. The tracker must measure the drift from the
    images and the cloud alone (no terrain data) and keep the eyes from diverging."""
    from hyperstereo.drift import DriftTracker
    c = ComfortConfig()
    yaw = 30.0
    tr = DriftTracker(K)
    rect = FeatureRectifier(K)
    # reference window (first 2 s), then three consecutive frames after the drift so the
    # rectifier yaw feedback converges
    for t, fwd, dyaw in ((0.0, 0.0, 0.0), (6.0, 80.0, drift), (6.1, 80.0, drift), (6.2, 80.0, drift)):
        ctr = np.array([0.0, 0.0, 100.0]) + forward_vec(yaw) * fwd
        pl, pr = ctr - right_vec(yaw) * B / 2, ctr + right_vec(yaw) * B / 2
        Rl, Rr = cam_rotation(yaw, -3, 0.1), cam_rotation(yaw + dyaw, -2.7, -0.2)
        il, rl = terrain.render(pl, Rl, K, W, H)
        ir, rr = terrain.render(pr, Rr, K, W, H)
        rect.reset()
        res = rect.estimate(il, ir, yaw_deg=tr.yaw_deg)
        conv = tr.step(res, cam_rotation(yaw, -3, 0), pl, B, t)
    assert conv.method == "tracked"
    assert conv.yaw_corr_deg == pytest.approx(drift, abs=0.03)
    m = ground_mask(K, W, H, yaw, -3, 0, 100, B, c)
    cm = comfort_metrics(K, W, H, ((pl, Rl), (pr, Rr)), (rl, rr), conv.H, conv.shift_px, m, c)
    assert cm.max_divergence_deg < 0.03
    assert cm.vert_p95_deg < 0.1


def test_stereo_mask_catches_what_flat_ground_misses(terrain):
    """At B = 200 m the terrain rises above the flat-ground assumption. The mask measured from
    the stereo pair must cover (nearly) all uncomfortable pixels without masking the sky."""
    from hyperstereo.stereo import stereo_mask
    c = ComfortConfig()
    yaw, B = 180.0, 200
    ctr = np.array([0.0, 0.0, terrain.height(0, 0) + 100.0])
    pl, pr = ctr - right_vec(yaw) * B / 2, ctr + right_vec(yaw) * B / 2
    Rl, Rr = cam_rotation(yaw, -3, 0.2), cam_rotation(yaw, -3.3, -0.1)
    il, rl = terrain.render(pl, Rl, K, W, H)
    ir, rr = terrain.render(pr, Rr, K, W, H)
    res = FeatureRectifier(K).estimate(il, ir, yaw_deg=0.0)
    conv = auto_convergence(res, K, cam_rotation(yaw, -3, 0), pl, B, None, known_rel_yaw_deg=0.0,
                            inf_margin_px=calib_margin_px(K))
    flat = ground_mask(K, W, H, yaw, -3, 0, 100, B, c)
    sm, smr, _ = stereo_mask(il, ir, conv.H, conv.shift_px, K, c, flat, rect=res)
    poses = ((pl, Rl), (pr, Rr))
    cf = comfort_metrics(K, W, H, poses, (rl, rr), conv.H, conv.shift_px, flat, c)
    cs = comfort_metrics(K, W, H, poses, (rl, rr), conv.H, conv.shift_px, sm, c)
    assert cf.missed_frac > 0.02
    assert cs.missed_frac < 0.003
    assert cs.overmask_frac < 0.06
    sky = ~np.isfinite(rl)
    assert sm[sky].max() < 0.5
    assert smr.shape == sm.shape


def test_drift_tracker_reanchors_after_a_large_baseline_change(terrain):
    from hyperstereo.drift import DriftTracker
    tr = DriftTracker(K, rebase_frac=0.1)
    rect = FeatureRectifier(K)
    yaw = 30.0
    for t, B in ((0.0, 100.0), (3.0, 95.0), (6.0, 85.0)):
        pl, pr = np.array([0.0, 0.0, 100.0]) - right_vec(yaw) * B / 2, np.array([0.0, 0.0, 100.0]) + right_vec(yaw) * B / 2
        il, _ = terrain.render(pl, cam_rotation(yaw, -3, 0), K, W, H)
        ir, _ = terrain.render(pr, cam_rotation(yaw, -3, 0), K, W, H)
        conv = tr.step(rect.estimate(il, ir, yaw_deg=tr.yaw_deg), cam_rotation(yaw, -3, 0), pl, B, t)
        if t == 3.0:
            assert conv.method == "tracked" and tr.ref_baseline == 100.0   # within 10%: keeps the cloud
    assert conv.method == "calibrated" and tr.ref_baseline == 85.0          # 15% narrower: new reference
