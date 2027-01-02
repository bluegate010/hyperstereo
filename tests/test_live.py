import threading
import time

import numpy as np
import pytest

from hyperstereo.config import Config
from hyperstereo.live import LiveSession, terrain_assets
from hyperstereo.terrain import Terrain


@pytest.fixture(scope="module")
def terrain():
    return Terrain.generate()


def test_terrain_assets(terrain):
    a = terrain_assets(terrain)
    n = terrain.heights.shape[0]
    assert len(a["height.bin"]) == n * n * 4
    assert a["albedo.png"][:4] == b"\x89PNG" and a["detail.png"][:4] == b"\x89PNG"


def test_live_session_launches_and_streams_snapshots(terrain):
    s = LiveSession(Config(), sitl=False, heading=0.0, baseline=50.0, terrain=terrain)
    th = threading.Thread(target=s.run, daemon=True)
    th.start()
    try:
        time.sleep(0.3)
        s.handle({"type": "cmd", "cmd": {"start": True}})
        s.handle({"type": "axes", "fwd": 5.0, "right": 0.0, "up": 0.0, "pitch": 0.0})  # clamped to 1
        s.handle({"type": "toggle", "flag": "rectify"})
        s.handle({"type": "cmd", "cmd": {"bogus": True}})  # unknown keys are dropped
        time.sleep(1.0)
        with s.lock:
            snap = s.snapshot
        assert snap["mode"] == "ASSEMBLING"
        assert s.axes["fwd"] == 1.0
        assert snap["flags"]["rectify"] is False
        assert len(snap["cams"]) == 2 and len(snap["cams"][0]["R"]) == 9
        # Column-major camera axes must be orthonormal.
        R = np.array(snap["cams"][0]["R"]).reshape(3, 3).T
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
        assert snap["e_lim_deg"] < 0
        s.handle({"type": "reset"})
        time.sleep(0.3)
        with s.lock:
            snap = s.snapshot
        assert snap["mode"] == "IDLE" and snap["flags"]["rectify"] is True
    finally:
        s.stop.set()
        th.join(timeout=2)


def test_mask_worker_round_trip(terrain):
    """Frames packed like the browser's readback (gray, rows bottom-up, already rectified)
    come back as two eye masks that cover the uncomfortable near ground but not the sky."""
    from hyperstereo.camera import cam_rotation, intrinsics
    from hyperstereo.geometry import right_vec
    from hyperstereo.live import MaskWorker, pack, unpack
    from hyperstereo.stereo import to_gray, true_disparity

    cfg = Config()
    s = LiveSession(cfg, sitl=False, heading=0.0, baseline=200.0, terrain=terrain)
    s.mask_ctx = (100.0, 200.0)
    w, h, hfov, yaw, B = 480, 270, 60.0, 180.0, 200.0
    K = intrinsics(w, h, hfov)
    ctr = np.array([0.0, 0.0, terrain.height(0, 0) + 100.0])
    pl, pr = ctr - right_vec(yaw) * B / 2, ctr + right_vec(yaw) * B / 2
    R = cam_rotation(yaw, -3, 0)
    il, rl = terrain.render(pl, R, K, w, h)
    ir, _ = terrain.render(pr, R, K, w, h)
    hdr = {"id": 7, "w": w, "h": h, "hfov": hfov, "shift_ndc": [0.0, 0.0],
           "posL": pl.tolist(), "posR": pr.tolist(), "RL": R.T.tolist(), "RR": R.T.tolist()}
    mw = MaskWorker(s, check=True)
    reply, job = mw.compute(pack(hdr, np.flipud(to_gray(il)), np.flipud(to_gray(ir))))
    rh, body = unpack(reply)
    assert rh["id"] == 7 and len(body) == 2 * w * h
    ml = np.flipud(np.frombuffer(body[:w * h], np.uint8).reshape(h, w)) / 255.0
    dx, _, _ = true_disparity(K, w, h, pl, R, pr, R, rl, np.eye(3), 0.0, step=1)
    need = dx > cfg.comfort.max_crossed_disparity_deg / (cfg.comfort.display_hfov_deg / w)
    assert (need & (ml < 0.5)).mean() < 0.005
    assert (~need & (ml >= 0.5)).mean() < 0.08
    assert ml[~np.isfinite(rl)].max() < 0.5
    mw.score(job)
    summ = mw.summary()
    assert summ["checked"] == 1 and summ["missed"]["worst"] < 0.005
    assert summ["missed_flat"]["worst"] > summ["missed"]["worst"]
    # M cycles stereo -> flat -> off -> stereo
    for want in ("flat", "off", "stereo"):
        s.handle({"type": "toggle", "flag": "mask"})
        assert s.flags["mask"] == want


def test_fast_start_reaches_stereo_quickly_then_runs_in_real_time(terrain):
    cfg = Config()
    cfg.sim.gps_sigma_m = 0.02
    s = LiveSession(cfg, sitl=False, heading=0.0, baseline=50.0, terrain=terrain, fast_start=True)
    th = threading.Thread(target=s.run, daemon=True)
    th.start()
    try:
        time.sleep(0.2)
        s.handle({"type": "cmd", "cmd": {"start": True}})
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20.0:
            with s.lock:
                snap = s.snapshot
            if snap and snap["mode"] == "STEREO":
                break
            time.sleep(0.05)
        wall = time.monotonic() - t0
        assert snap["mode"] == "STEREO" and snap["t"] > 40.0 and wall < 15.0
        # Back to real time: sim time now advances at about wall-clock rate.
        t_sim, t_wall = snap["t"], time.monotonic()
        time.sleep(1.0)
        with s.lock:
            snap = s.snapshot
        rate = (snap["t"] - t_sim) / (time.monotonic() - t_wall)
        assert 0.7 < rate < 1.2 and not s.warp
    finally:
        s.stop.set()
        th.join(timeout=2)


def test_mask_worker_sets_the_view_cap_from_the_stereo_mask(terrain):
    """A mask frame of a near, steep view gives a cap below the current baseline, and the
    session uses it in place of the sim depth sensor while it is fresh."""
    import struct
    from hyperstereo.camera import cam_rotation, intrinsics
    from hyperstereo.geometry import right_vec
    from hyperstereo.live import MaskWorker, pack
    cfg = Config()
    s = LiveSession(cfg, sitl=False, heading=0.0, baseline=200.0, terrain=terrain)
    w, h, B = 240, 135, 200.0
    K = intrinsics(w, h, 60.0)
    R = cam_rotation(0.0, -3.0, 0.0)
    c = np.array([2000.0, 0.0, 100.0])
    pl, pr = c - right_vec(0.0) * B / 2, c + right_vec(0.0) * B / 2
    gray = lambda img: np.flipud((img.mean(axis=2) * 255).clip(0, 255).astype(np.uint8))
    il, _ = terrain.render(pl, R, K, w, h)
    ir, _ = terrain.render(pr, R, K, w, h)
    s.mask_ctx = (100.0, B)
    hdr = {"id": 1, "w": w, "h": h, "hfov": 60.0, "RL": R.T.tolist(), "RR": R.T.tolist(),
           "posL": pl.tolist(), "posR": pr.tolist()}
    MaskWorker(s, check=False).compute(pack(hdr, gray(il), gray(ir)))
    _, cap, near = s.mask_cap
    assert 60.0 < cap < 170.0 and cap <= near


def test_rectifier_on_raw_frames_corrects_the_right_eye_and_reports_lock(terrain):
    """R7: raw right frame with a gimbal error -> the correction it reports makes the right
    camera parallel to the left; a textureless frame loses lock and stereo fades to 2D."""
    from hyperstereo.camera import cam_rotation, intrinsics
    from hyperstereo.geometry import right_vec
    from hyperstereo.live import MaskWorker, pack
    from hyperstereo.stereo import small_rotation
    cfg = Config()
    s = LiveSession(cfg, sitl=False, heading=0.0, baseline=100.0, terrain=terrain)
    w, h, B = 480, 270, 100.0
    K = intrinsics(w, h, 60.0)
    RL = cam_rotation(0.0, -3.0, 0.0)
    RR = RL @ small_rotation(*np.radians([0.6, 0.0, -0.8]))     # pitch and roll error, yaw calibrated
    c = np.array([0.0, 0.0, 100.0])
    pl, pr = c - right_vec(0.0) * B / 2, c + right_vec(0.0) * B / 2
    gray = lambda img: np.flipud((img.mean(axis=2) * 255).clip(0, 255).astype(np.uint8))
    il, _ = terrain.render(pl, RL, K, w, h)
    ir, _ = terrain.render(pr, RR, K, w, h)
    hdr = {"id": 1, "w": w, "h": h, "hfov": 60.0, "RL": RL.T.tolist(), "RR": RR.T.tolist(),
           "posL": pl.tolist(), "posR": pr.tolist(), "raw": True, "mask": False}
    mw = MaskWorker(s, check=False)
    for i in range(3):
        mw.compute(pack({**hdr, "id": i}, gray(il), gray(ir)))
    assert s.lock_info[0]
    err = np.degrees(np.arccos(np.clip((np.trace(RL.T @ RR @ s.rect_S.T) - 1) / 2, -1, 1)))
    assert err < 0.15
    good = s.rect_S.copy()
    flat = np.full((h, w), 128, np.uint8)
    mw.compute(pack({**hdr, "id": 9}, flat, flat))
    assert not s.lock_info[0]
    assert np.allclose(s.rect_S, good)   # holds the last good estimate


def test_about_face_swaps_which_drone_feeds_each_eye(terrain):
    cfg = Config()
    cfg.sim.gps_sigma_m = 0.02
    s = LiveSession(cfg, sitl=False, heading=0.0, baseline=50.0, terrain=terrain, fast_start=True)
    th = threading.Thread(target=s.run, daemon=True)
    th.start()

    def wait(pred, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with s.lock:
                snap = s.snapshot
            if snap and pred(snap):
                return snap
            time.sleep(0.02)
        raise AssertionError(f"timed out; last mode {snap and snap['mode']}")

    try:
        time.sleep(0.2)
        s.handle({"type": "cmd", "cmd": {"start": True}})
        before = wait(lambda sn: sn["mode"] == "STEREO", 20.0)
        s.handle({"type": "cmd", "cmd": {"about_face": True}})
        mid = wait(lambda sn: sn["mode"] == "ABOUT_FACE" and sn["t"] > before["t"] + 2.0, 10.0)
        # the 2D feed shows the turn: the camera heading is partway round
        fwd = lambda sn, i: np.array(sn["cams"][i]["R"]).reshape(3, 3)
        assert mid["alpha"] == 0.0 and not np.allclose(fwd(mid, 0), fwd(before, 0), atol=0.1)
        after = wait(lambda sn: sn["mode"] == "STEREO" and sn["face"] == 1, 20.0)
        # same two cameras, swapped between the eyes: positions barely moved
        for i in (0, 1):
            assert np.linalg.norm(np.subtract(after["cams"][i]["pos"], before["cams"][1 - i]["pos"])) < 2.0
    finally:
        s.stop.set()
        th.join(timeout=2)
