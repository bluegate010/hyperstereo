import pytest
import numpy as np

from hyperstereo.config import SimConfig
from hyperstereo.controller import Setpoint
from hyperstereo.sim import SimVehicle


def _ground_speed(wind_east, goal_east, seconds=60.0):
    cfg = SimConfig(gust_sigma_mps=0.0, max_airspeed_mps=10.5)
    rng = np.random.default_rng(1)
    v = SimVehicle(cfg, (0.0, 0.0, 50.0), rng, np.random.default_rng(2))
    sp = Setpoint(pos=np.array([0.0, goal_east, 50.0]), yaw_deg=90.0, gimbal_yaw_deg=90.0, gimbal_pitch_deg=0.0)
    for _ in range(int(seconds / 0.02)):
        v.step(0.02, sp, np.array([0.0, wind_east, 0.0]))
    return abs(v.v[1])


def test_airspeed_limit_caps_ground_speed_into_a_headwind():
    # 6 m/s wind toward east; flying west is a 6 m/s headwind: ~10.5 - 6 m/s over the ground.
    assert _ground_speed(6.0, -5000.0) == __import__("pytest").approx(4.5, abs=0.3)
    # Downwind the speed limit of the position controller (12 m/s) applies instead.
    assert _ground_speed(6.0, 5000.0) > 11.0
    # Calm air: airspeed-limited at ~10.5 m/s.
    assert _ground_speed(0.0, -5000.0) == __import__("pytest").approx(10.5, abs=0.3)


def test_frame_skew_takes_the_right_pose_from_earlier():
    from hyperstereo.runner import _pose_at
    from hyperstereo.sim import CameraPose
    hist = [(0.02 * k, CameraPose(np.array([6.0 * 0.02 * k, 0.0, 100.0]), 10.0 + k, -3.0, 0.0)) for k in range(10)]
    p = _pose_at(hist, 0.155)                # between steps 7 and 8, nearer 8
    assert p.pos[0] == pytest.approx(0.93) and p.yaw_deg == 18.0
    assert _pose_at(hist, -1.0).yaw_deg == 10.0 and _pose_at(hist, 9.0).yaw_deg == 19.0
