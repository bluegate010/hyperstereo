import numpy as np
import pytest

from hyperstereo.calibration import bearing_deg
from hyperstereo.config import Config
from hyperstereo.controller import FormationController, Mode, PilotInput, VehicleState
from hyperstereo.geometry import Formation, step_heading, wrap_deg
from hyperstereo.runner import Scenario, fly, summarize_flight


def perfect_states(out):
    """Vehicles that sit exactly on their setpoints with perfect gimbals and strobe sightings."""
    sps = (out.left, out.right)
    return tuple(VehicleState(pos=sp.pos.copy(), vel=np.zeros(3), cam_yaw_deg=sp.gimbal_yaw_deg,
                              cam_pitch_deg=sp.gimbal_pitch_deg,
                              strobe_bearing_deg=bearing_deg(sp.pos, sps[1 - i].pos))
                 for i, sp in enumerate(sps))


def run_ideal(ctrl, pilot_fn, seconds, dt=0.02, t0=0.0):
    ll, lr = ctrl.launch
    states = (VehicleState(ll.copy(), np.zeros(3)), VehicleState(lr.copy(), np.zeros(3)))
    t = t0
    log = []
    while t < t0 + seconds:
        out = ctrl.update(t, dt, pilot_fn(t), states)
        states = perfect_states(out)
        log.append((t, out))
        t += dt
    return log


def test_slots_perpendicular_to_heading():
    f = Formation(np.array([0.0, 0.0, 100.0]), 90.0, 60.0)
    l, r = f.slots()
    assert np.allclose(l, [30.0, 0.0, 100.0])   # looking east, left is north
    assert np.allclose(r, [-30.0, 0.0, 100.0])
    assert np.linalg.norm(l - r) == pytest.approx(60.0)


def test_signed_rotation_direction():
    h, rem = 350.0, -180.0
    for _ in range(200):
        h, rem = step_heading(h, rem, 1.0)
    assert rem == 0.0 and h == pytest.approx(170.0)


def make_ctrl(**kw):
    cfg = Config().controller
    for k, v in kw.items():
        setattr(cfg, k, v)
    return FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]),
                               heading_deg=0.0, baseline_m=50.0)


def test_assembly_reaches_stereo_and_rotation_returns_to_stereo():
    ctrl = make_ctrl()
    log = run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    assert log[-1][1].mode == Mode.STEREO and log[-1][1].stereo_alpha == 1.0

    log = run_ideal(ctrl, lambda t: PilotInput(rotate_deg=180.0 if t < 10.01 else None), 40.0, t0=10.0)
    modes = [o.mode for _, o in log]
    assert Mode.TRANSIT in modes and modes[-1] == Mode.STEREO
    # Stereo is never shown during the maneuver
    assert all(o.stereo_alpha == 0.0 for _, o in log if o.mode == Mode.TRANSIT)
    # Arc keeps separation equal to the baseline throughout
    seps = [np.linalg.norm(o.left.pos - o.right.pos) for _, o in log]
    assert min(seps) == pytest.approx(50.0, abs=1e-6)
    assert wrap_deg(ctrl.formation.heading_deg - 180.0) == pytest.approx(0.0, abs=1e-6)


def test_small_baseline_change_is_live_large_one_is_a_maneuver():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    log = run_ideal(ctrl, lambda t: PilotInput(baseline_m=54.0 if t < 10.01 else None), 10.0, t0=10.0)
    assert all(o.mode == Mode.STEREO for _, o in log)
    assert ctrl.formation.baseline_m == pytest.approx(54.0)
    log = run_ideal(ctrl, lambda t: PilotInput(baseline_m=100.0 if t < 20.01 else None), 30.0, t0=20.0)
    assert Mode.TRANSIT in [o.mode for _, o in log]
    assert ctrl.formation.baseline_m == pytest.approx(100.0)
    assert log[-1][1].mode == Mode.STEREO


def test_baseline_clamped_to_configured_range():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    run_ideal(ctrl, lambda t: PilotInput(baseline_m=500.0 if t < 10.01 else None), 30.0, t0=10.0)
    assert ctrl.formation.baseline_m == pytest.approx(200.0)


def test_unhealthy_vehicle_triggers_hold_and_mono_from_healthy_drone():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    out = ctrl.update(10.0, 0.02, PilotInput(), (
        VehicleState(ctrl.formation.slots()[0], np.zeros(3), healthy=False),
        VehicleState(ctrl.formation.slots()[1], np.zeros(3))))
    assert out.mode == Mode.HOLD and out.stereo_alpha == 0.0 and out.mono_source == "R"


def test_separation_violation_holds_with_vertical_split():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    p = np.array([0.0, 0.0, 100.0])
    out = ctrl.update(10.0, 0.02, PilotInput(), (VehicleState(p, np.zeros(3)),
                                                 VehicleState(p + [0, 3, 0], np.zeros(3))))
    assert out.mode == Mode.HOLD
    assert abs(out.left.pos[2] - out.right.pos[2]) >= ctrl.cfg.hold_vertical_split_m


def test_assembly_paths_are_altitude_separated_when_crossing():
    """Heading 180 puts the left slot on the east, so the drones must cross over."""
    cfg = Config().controller
    ctrl = FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]), heading_deg=180.0)
    ctrl.update(0.0, 0.02, PilotInput(start=True), (VehicleState(ctrl.launch[0], np.zeros(3)),
                                                     VehicleState(ctrl.launch[1], np.zeros(3))))
    (l1, r1), (l2, r2), _ = ctrl.waypoints
    assert l1[2] - r1[2] == pytest.approx(cfg.assembly_alt_split_m)
    assert l2[2] - r2[2] == pytest.approx(cfg.assembly_alt_split_m)


def test_resume_after_interrupted_rotation_uses_final_heading():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    run_ideal(ctrl, lambda t: PilotInput(rotate_deg=90.0 if t < 10.01 else None), 2.0, t0=10.0)
    assert ctrl.mode == Mode.TRANSIT and ctrl.rotate_remaining != 0
    sl, sr = ctrl.formation.slots()
    ctrl.update(12.0, 0.02, PilotInput(), (VehicleState(sl, np.zeros(3), healthy=False),
                                           VehicleState(sr, np.zeros(3))))
    out = ctrl.update(12.02, 0.02, PilotInput(resume=True), (VehicleState(sl, np.zeros(3)),
                                                             VehicleState(sr, np.zeros(3))))
    assert out.mode == Mode.ASSEMBLING
    assert ctrl.formation.heading_deg == pytest.approx(90.0) and ctrl.rotate_remaining == 0.0
    assert out.left.gimbal_yaw_deg == pytest.approx(90.0)


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_simulated_tour_with_wind_and_gps_noise(seed):
    cfg = Config()
    cfg.sim.seed = seed
    scn = Scenario.load("scenarios/tour.json")
    rows, _, events = fly(scn, cfg, 0.0)
    s = summarize_flight(rows, events, cfg)
    assert s["final_mode"] == "LANDED"
    assert s["holds"] == 0
    assert len(s["stereo_gaps_s"]) == 4
    assert s["min_separation_airborne_m"] > cfg.controller.min_separation_m
    assert s["stereo_baseline_err_max_m"] < 5.0


def test_gimbals_do_not_slew_until_fade_out_completes():
    ctrl = make_ctrl()
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    log = run_ideal(ctrl, lambda t: PilotInput(rotate_deg=90.0 if t < 10.01 else None), 3.0, t0=10.0)
    fading = [o for _, o in log if o.mode == Mode.FADING_OUT]
    assert fading and all(o.left.gimbal_yaw_deg == pytest.approx(0.0) for o in fading)
    transit = [o for _, o in log if o.mode == Mode.TRANSIT]
    assert transit and transit[0].left.gimbal_yaw_deg == pytest.approx(90.0)


def test_mutual_sighting_calibration_recovers_camera_yaw_errors():
    """Each camera's true yaw is its estimate plus an unknown error. Strobe sightings plus
    the (RTK) positions must recover the errors, and the gimbal commands must cancel them."""
    cfg = Config().controller
    err = (1.7, -0.9)
    ctrl = FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]),
                               heading_deg=20.0, baseline_m=60.0)
    ll, lr = ctrl.launch
    states = (VehicleState(ll.copy(), np.zeros(3)), VehicleState(lr.copy(), np.zeros(3)))
    t, modes = 0.0, []
    while t < 120.0:
        out = ctrl.update(t, 0.02, PilotInput(start=t < 0.01), states)
        modes.append(out.mode)
        sps = (out.left, out.right)
        # perfect gimbal tracking of the command; the image sees the true (biased) attitude
        states = tuple(VehicleState(pos=sp.pos.copy(), vel=np.zeros(3), cam_yaw_deg=sp.gimbal_yaw_deg,
                                    cam_pitch_deg=sp.gimbal_pitch_deg,
                                    strobe_bearing_deg=(bearing_deg(sp.pos, sps[1 - i].pos) - err[i]) % 360)
                       for i, sp in enumerate(sps))
        if out.mode == Mode.STEREO:
            break
        t += 0.02
    assert Mode.CALIBRATING in modes and out.mode == Mode.STEREO
    assert out.yaw_calibrated
    assert np.allclose(out.yaw_corr_deg, err, atol=1e-6)
    # true camera yaw = command + error = formation heading
    for sp, e in zip((out.left, out.right), err):
        assert wrap_deg(sp.gimbal_yaw_deg + e - out.formation.heading_deg) == pytest.approx(0.0, abs=1e-6)


def test_calibration_times_out_without_sightings():
    cfg = Config().controller
    ctrl = FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]), baseline_m=50.0)
    ll, lr = ctrl.launch
    states = (VehicleState(ll.copy(), np.zeros(3)), VehicleState(lr.copy(), np.zeros(3)))
    events, t = [], 0.0
    while t < 120.0:
        out = ctrl.update(t, 0.02, PilotInput(start=t < 0.01), states)
        events += out.events
        states = tuple(VehicleState(pos=sp.pos.copy(), vel=np.zeros(3), cam_yaw_deg=sp.gimbal_yaw_deg,
                                    cam_pitch_deg=sp.gimbal_pitch_deg) for sp in (out.left, out.right))
        if out.mode == Mode.STEREO:
            break
        t += 0.02
    assert out.mode == Mode.STEREO and not out.yaw_calibrated
    assert any("calibration timed out" in e for e in events)


def test_calibration_waits_until_drones_are_settled():
    """Without calibrate-on-the-move: sightings taken while the drones are still converging
    on their slots are biased by position-estimate lag (seen on ArduCopter SITL), so none
    may be used until they're still."""
    cfg = Config().controller
    cfg.calib_on_move = False
    ctrl = FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]), baseline_m=50.0)
    ctrl.mode = Mode.CALIBRATING
    ctrl._arrived("test")
    sl, sr = ctrl.formation.slots()
    t = 0.0
    for _ in range(200):  # 4 s on the slots but still moving at 3 m/s, gimbals on target
        yl, yr = ctrl._sighting_yaws()
        states = tuple(VehicleState(pos=p.copy(), vel=np.array([3.0, 0.0, 0.0]), cam_yaw_deg=y,
                                    strobe_bearing_deg=bearing_deg(p, q) - 1.0)
                       for p, q, y in ((sl, sr, yl), (sr, sl, yr)))
        out = ctrl.update(t, 0.02, PilotInput(), states)
        t += 0.02
    assert out.mode == Mode.CALIBRATING and not out.yaw_calibrated
    assert ctrl.cal_samples == ([], [])


def _sight_in_motion(cfg, vel_l, vel_r, offset=(0.0, 0.0), seconds=3.0):
    ctrl = FormationController(cfg, np.array([0.0, -5.0, 0.0]), np.array([0.0, 5.0, 0.0]), baseline_m=50.0)
    ctrl.mode = Mode.CALIBRATING
    ctrl._arrived("test")
    sl, sr = ctrl.formation.slots()
    pl, pr = sl + np.array([offset[0], 0, 0]), sr + np.array([offset[1], 0, 0])
    t, out = 0.0, None
    for _ in range(int(seconds / 0.02)):
        yl, yr = ctrl._sighting_yaws()
        states = (VehicleState(pos=pl.copy(), vel=np.array(vel_l, float), cam_yaw_deg=yl,
                               strobe_bearing_deg=bearing_deg(pl, pr) - 1.0),
                  VehicleState(pos=pr.copy(), vel=np.array(vel_r, float), cam_yaw_deg=yr,
                               strobe_bearing_deg=bearing_deg(pr, pl) + 0.5))
        out = ctrl.update(t, 0.02, PilotInput(), states)
        if out.mode != Mode.CALIBRATING:
            break
        t += 0.02
    return ctrl, out


def test_calibrates_on_the_move_when_the_drones_move_together():
    """Both drones still 15 m short of their slots and closing at 3 m/s side by side: the
    bearing between them isn't changing, so sightings count."""
    cfg = Config().controller
    ctrl, out = _sight_in_motion(cfg, [3.0, 0, 0], [3.0, 0, 0], offset=(-15.0, -15.0))
    assert out.yaw_calibrated
    assert ctrl.yaw_corr[0] == pytest.approx(1.0, abs=1e-6) and ctrl.yaw_corr[1] == pytest.approx(-0.5, abs=1e-6)


def test_no_sightings_while_the_drones_move_across_the_line_between_them():
    cfg = Config().controller
    ctrl, out = _sight_in_motion(cfg, [3.0, 0, 0], [0.5, 0, 0], offset=(-15.0, 0.0))
    assert out.mode == Mode.CALIBRATING and ctrl.cal_samples == ([], [])
    ctrl, out = _sight_in_motion(cfg, [3.0, 0, 0], [3.0, 0, 0], offset=(-30.0, -30.0))   # too far from slots
    assert ctrl.cal_samples == ([], [])


def make_ctrl_b(b, **kw):
    ctrl = make_ctrl(**kw)
    return FormationController(ctrl.cfg, *ctrl.launch, heading_deg=0.0, baseline_m=b)


def run_capped(ctrl, cap_fn, seconds, t0, pilot_fn=lambda t: PilotInput()):
    """Like run_ideal, feeding a view cap measurement each tick."""
    dt, t, out, log = 0.02, t0, None, []
    states = (VehicleState(ctrl.formation.slots()[0], np.zeros(3)),
              VehicleState(ctrl.formation.slots()[1], np.zeros(3)))
    while t < t0 + seconds:
        ctrl.set_view_cap(cap_fn(t))
        out = ctrl.update(t, dt, pilot_fn(t), states)
        states = perfect_states(out)
        log.append((t, out.mode, out.formation.baseline_m))
        t += dt
    return out, log


def test_view_cap_narrows_live_in_stereo_and_widens_back():
    ctrl = make_ctrl_b(200.0)
    out, _ = run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    assert out.mode == Mode.STEREO and ctrl.formation.baseline_m == pytest.approx(200.0)
    # A nearby ridge comes into view: cap 120 m. Stereo stays on while the formation narrows.
    out, log = run_capped(ctrl, lambda t: 120.0, 60.0, 15.0)
    assert all(m == Mode.STEREO for _, m, _ in log)
    assert abs(ctrl.formation.baseline_m - 120.0) <= ctrl.cfg.view_cap_deadband_m + 0.5
    # It narrows at the cap rate, not the slow live-tweak rate.
    t_reach = next(t for t, _, b in log if b < 125.0)
    assert t_reach - 15.0 < 80.0 / ctrl.cfg.view_cap_shrink_rate_mps + 3.0
    # Noise within the deadband doesn't make it hunt.
    b0 = ctrl.formation.baseline_m
    rng = np.random.default_rng(0)
    run_capped(ctrl, lambda t: 120.0 + rng.normal(0, 1.0), 20.0, 75.0)
    assert abs(ctrl.formation.baseline_m - b0) < 1.5
    # The view opens up again: back to the pilot's 200 m, live and gradually.
    out, log = run_capped(ctrl, lambda t: 1e9, 400.0, 95.0)
    assert all(m == Mode.STEREO for _, m, _ in log)
    assert out.formation.baseline_m == pytest.approx(200.0)
    assert out.baseline_goal_m == pytest.approx(200.0)


def test_view_cap_applies_during_transit_and_ignores_calibration_views():
    ctrl = make_ctrl_b(50.0)
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 15.0)
    # Pilot asks for 200 m but the view only allows 140 m: the maneuver flies to 140 m.
    out, log = run_capped(ctrl, lambda t: 140.0 if ctrl.mode != Mode.CALIBRATING else 60.0, 90.0, 15.0,
                          lambda t: PilotInput(baseline_m=200.0 if t < 15.01 else None))
    assert ctrl.baseline_target == 200.0
    assert any(m == Mode.CALIBRATING for _, m, _ in log)   # its (sideways) view is ignored
    assert out.mode == Mode.STEREO
    assert ctrl.formation.baseline_m == pytest.approx(140.0, abs=1.0)


def test_view_cap_off():
    ctrl = make_ctrl_b(200.0)
    ctrl.cfg.view_cap = False
    run_capped(ctrl, lambda t: 80.0, 30.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    assert ctrl.formation.baseline_m == pytest.approx(200.0)


def test_too_near_view_fades_to_2d_and_returns():
    ctrl = make_ctrl_b(100.0)
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    assert ctrl.mode == Mode.STEREO
    # A slope fills the view: even 50 m would leave > 80% beyond the limit.
    out, _ = run_capped(ctrl, lambda t: 1e9, 0.02, 15.0)
    for i in range(750):
        ctrl.set_view_cap(30.0, 30.0)
        out = ctrl.update(15.02 + i * 0.02, 0.02, PilotInput(), perfect_states(out))
    assert out.mode == Mode.NEAR_2D and out.stereo_alpha == 0.0
    assert out.formation.baseline_m == pytest.approx(50.0, abs=0.5)   # flew to the minimum meanwhile
    # Borderline (between 50 and 60 m): stays 2D (hysteresis).
    for i in range(500):
        ctrl.set_view_cap(55.0, 55.0)
        out = ctrl.update(30.02 + i * 0.02, 0.02, PilotInput(), perfect_states(out))
    assert out.mode == Mode.NEAR_2D
    # Clear: back to stereo through settling, without recalibrating.
    modes = []
    for i in range(1000):
        ctrl.set_view_cap(1e9, 1e9)
        out = ctrl.update(40.02 + i * 0.02, 0.02, PilotInput(), perfect_states(out))
        modes.append(out.mode)
    assert out.mode == Mode.STEREO and Mode.CALIBRATING not in modes
    # ...and widens back live (slowly) toward the pilot's 100 m.
    assert 50.0 < out.formation.baseline_m < 100.0 and ctrl.baseline_target == 100.0


def test_too_near_blocks_stereo_after_a_maneuver():
    ctrl = make_ctrl_b(50.0)
    out = None
    for i in range(1500):
        ctrl.set_view_cap(30.0, 30.0)
        states = perfect_states(out) if out else (VehicleState(ctrl.launch[0].copy(), np.zeros(3)),
                                                   VehicleState(ctrl.launch[1].copy(), np.zeros(3)))
        out = ctrl.update(i * 0.02, 0.02, PilotInput(start=i == 0), states)
        assert out.stereo_alpha == 0.0
    assert out.mode == Mode.NEAR_2D


def test_view_cap_reaches_the_minimum_baseline_despite_deadband():
    ctrl = make_ctrl_b(100.0)
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    run_capped(ctrl, lambda t: 30.0, 60.0, 15.0)   # below the minimum: goal is the minimum
    assert ctrl.mode == Mode.STEREO
    assert ctrl.formation.baseline_m == pytest.approx(ctrl.cfg.baseline_min_m, abs=0.1)


def _fly_slow_drones(ctrl, vmax, seconds, t0):
    """Drones that chase their setpoints at no more than vmax m/s (a headwind)."""
    out = None
    states = None
    events = []
    for i in range(int(seconds / 0.02)):
        if out is None:
            out, _ = run_capped(ctrl, lambda t: 1e9, 0.02, t0)
            states = perfect_states(out)
        out = ctrl.update(t0 + i * 0.02, 0.02, PilotInput(v_forward=6.0), states)
        events += out.events
        new = []
        for st, sp in zip(states, (out.left, out.right)):
            d = sp.pos - st.pos
            n = np.linalg.norm(d)
            step = d if n <= vmax * 0.02 else d / n * vmax * 0.02
            new.append(VehicleState(pos=st.pos + step, vel=step / 0.02, cam_yaw_deg=sp.gimbal_yaw_deg,
                                    cam_pitch_deg=sp.gimbal_pitch_deg))
        states = tuple(new)
    return out, events


def test_speed_leash_keeps_the_formation_with_slow_drones():
    ctrl = make_ctrl_b(100.0)
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    assert ctrl.mode == Mode.STEREO
    c0 = ctrl.formation.center.copy()
    out, events = _fly_slow_drones(ctrl, 4.0, 200.0, 15.0)
    assert out.lag_m < ctrl.cfg.speed_leash_hard_m
    assert 0.5 < out.speed_frac < 0.8                 # ~4 of the pilot's 6 m/s
    assert any("speed limited" in e for e in events)
    assert np.linalg.norm(ctrl.formation.center - c0)[()] == pytest.approx(800.0, rel=0.05)
    assert out.mode == Mode.STEREO


def test_speed_leash_leaves_fast_drones_alone():
    ctrl = make_ctrl_b(100.0)
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    out, events = _fly_slow_drones(ctrl, 10.0, 60.0, 15.0)
    assert out.speed_frac == 1.0 and not any("speed limited" in e for e in events)


def test_speed_leash_off():
    ctrl = make_ctrl_b(100.0)
    ctrl.cfg.speed_leash = False
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    out, _ = _fly_slow_drones(ctrl, 4.0, 100.0, 15.0)
    assert out.speed_frac == 1.0 and out.lag_m > 150.0


def test_speed_ceiling_is_dropped_when_flying_another_way():
    ctrl = make_ctrl_b(100.0)
    run_capped(ctrl, lambda t: 1e9, 15.0, 0.0, lambda t: PilotInput(start=t < 0.05))
    _fly_slow_drones(ctrl, 4.0, 60.0, 15.0)
    assert np.isfinite(ctrl.speed_ceiling)
    states = perfect_states(ctrl.update(75.0, 0.02, PilotInput(), perfect_states(run_capped(ctrl, lambda t: 1e9, 0.02, 75.0)[0])))
    out = ctrl.update(75.04, 0.02, PilotInput(v_forward=-6.0), states)
    assert not np.isfinite(ctrl.speed_ceiling) and out.speed_frac == 1.0


def _rotate_log(**kw):
    ctrl = make_ctrl(**kw)
    run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05), 10.0)
    assert ctrl.mode == Mode.STEREO
    return ctrl, run_ideal(ctrl, lambda t: PilotInput(rotate_deg=90.0 if t < 10.01 else None), 20.0, t0=10.0)


def test_transit_profile_ramps_within_accel_and_stops_on_target():
    ctrl, log = _rotate_log(transit_profile=True, velocity_ff=True)
    transit = [(t, o) for t, o in log if o.mode == Mode.TRANSIT]
    v = np.array([o.left.vel for _, o in transit])
    acc = np.linalg.norm(np.diff(v, axis=0), axis=1) / 0.02
    cfg = ctrl.cfg
    # tangential and centripetal limits combined, with a little finite-difference slack
    assert acc.max() <= np.hypot(cfg.transit_accel_mps2, cfg.transit_centripetal_mps2) * 1.05
    assert np.linalg.norm(v[0]) < 0.2 and np.linalg.norm(v[-1]) < 1.0      # starts and ends slow (last tick)
    assert max(np.linalg.norm(x) for x in v) <= cfg.transit_speed_mps + 1e-6
    assert ctrl.formation.heading_deg == pytest.approx(90.0)


def test_velocity_feed_forward_is_the_slot_velocity():
    ctrl, log = _rotate_log(velocity_ff=True)
    t, o = next((t, o) for t, o in log if o.mode == Mode.TRANSIT and np.linalg.norm(o.left.vel) > 1)
    # on the arc: speed = omega * B/2, perpendicular to the baseline
    half = ctrl.formation.baseline_m / 2
    omega = min(np.radians(ctrl.cfg.max_yaw_rate_dps), ctrl.cfg.transit_speed_mps / half)
    assert np.linalg.norm(o.left.vel) == pytest.approx(omega * half, rel=0.02)
    # finite difference along the chord: at most half a step (omega * dt / 2) off perpendicular
    cosang = np.dot(o.left.vel, o.left.pos - o.right.pos) / (np.linalg.norm(o.left.vel) * np.linalg.norm(o.left.pos - o.right.pos))
    assert abs(cosang) <= omega * 0.02
    ctrl, log = _rotate_log(velocity_ff=False)
    assert all(np.linalg.norm(o.left.vel) == 0.0 for _, o in log)


def test_gimbals_pan_to_sighting_angles_before_transit_ends():
    ctrl, log = _rotate_log()
    i = next(k for k, (_, o) in enumerate(log) if o.mode == Mode.CALIBRATING)
    before = [o for _, o in log[max(0, i - 40):i] if o.mode == Mode.TRANSIT]
    assert before and before[-1].sighting
    yl = before[-1].left.gimbal_yaw_deg
    assert abs(((yl - (90.0 + 90.0 - ctrl.yaw_corr[0])) + 180) % 360 - 180) < 1e-6   # final heading 90, pan +90


def test_about_face_turns_in_place_and_swaps_the_eyes():
    from hyperstereo.geometry import right_vec
    ctrl = make_ctrl()
    log = run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05, about_face=9.995 <= t < 10.015), 25.0)
    o0 = next(o for t, o in log if t >= 9.9)
    assert o0.mode == Mode.STEREO and o0.eyes == (0, 1)
    corr0 = o0.yaw_corr_deg
    turn = [o for _, o in log if o.mode == Mode.ABOUT_FACE]
    assert turn and all(o.stereo_alpha == 0.0 for o in turn)
    # the drones stay where they are (setpoints in drone order) while both yaw the same way
    for o in turn:
        assert np.allclose(o.left.pos, o0.left.pos) and np.allclose(o.right.pos, o0.right.pos)
        assert o.left.yaw_deg == pytest.approx(o.right.yaw_deg)
    turned = [wrap_deg(o.left.yaw_deg - o0.left.yaw_deg) % 360.0 for o in turn]
    assert turned == sorted(turned) and turned[-1] > 170.0
    assert len(turn) * 0.02 < 5.0                      # 180 deg at up to 60 deg/s
    end = next((t, o) for t, o in log if t > 10.0 and o.mode == Mode.STEREO)
    t_back, o1 = end
    assert t_back - 10.0 < 10.0                        # fade, turn, calibrate, settle, fade in
    assert o1.eyes == (1, 0) and o1.face_count == 1
    assert ctrl.formation.heading_deg == pytest.approx(180.0)
    # not pseudoscopic: drone 1 (launched on the right) now feeds the left eye, and it is on the
    # left of the new view; drone 0 is a full baseline to its right
    B = ctrl.formation.baseline_m
    assert np.dot(right_vec(180.0), o1.left.pos - o1.right.pos) == pytest.approx(B)
    assert np.allclose(o1.left.pos, o0.left.pos) and np.allclose(o1.right.pos, o0.right.pos)
    # each camera points at the new heading, with its own yaw correction
    assert o1.yaw_corr_deg == pytest.approx(corr0, abs=0.05)


def test_about_face_keeps_the_yaw_corrections_with_their_cameras_without_recalibrating():
    ctrl = make_ctrl(about_face_recalibrate=False)
    ctrl.yaw_corr = np.array([1.0, -2.0])     # pretend the calibration found these
    ctrl.yaw_calibrated = True
    log = run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05, about_face=9.995 <= t < 10.015), 20.0)
    modes = [o.mode for t, o in log if t > 10.0]
    assert Mode.CALIBRATING not in modes and modes[-1] == Mode.STEREO
    o = log[-1][1]
    assert o.eyes == (1, 0) and o.yaw_corr_deg == pytest.approx(tuple(ctrl.yaw_corr[::-1]))
    assert o.left.gimbal_yaw_deg == pytest.approx((180.0 - o.yaw_corr_deg[0]) % 360.0)


def test_rotation_requests_are_ignored_during_an_about_face():
    ctrl = make_ctrl()
    log = run_ideal(ctrl, lambda t: PilotInput(start=t < 0.05, about_face=9.995 <= t < 10.015,
                                               rotate_deg=45.0 if 11.995 <= t < 12.015 else None), 25.0)
    assert ctrl.formation.heading_deg == pytest.approx(180.0) and log[-1][1].mode == Mode.STEREO
