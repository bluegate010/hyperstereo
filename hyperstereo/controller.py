"""Formation controller and stereo-availability state machine.

The pilot flies a virtual vehicle (the formation center). Each tick the controller
turns pilot input plus both drones' estimated states into position/yaw/gimbal
setpoints and decides whether the headset should show stereo or a 2D feed.

Mode flow:

    IDLE --start--> ASSEMBLING --> CALIBRATING --> SETTLING --> FADING_IN --> STEREO
    STEREO --rotate / large baseline change--> FADING_OUT --> TRANSIT --> CALIBRATING ...
    STEREO --recover--> FADING_OUT --> RECOVERING --> LANDED
    STEREO / FADING_IN --view too near even at the minimum baseline--> FADING_OUT --> NEAR_2D
    SETTLING --view too near--> NEAR_2D --view clear for a few seconds--> FADING_IN
    any airborne mode --safety--> HOLD --resume--> ASSEMBLING (from current positions)

Rotation is flown as an arc around the formation center so the two drones stay on
opposite sides of it and their separation never drops below the baseline.

CALIBRATING (view already 2D) pans each gimbal to sight the other drone's strobe. The
RTK bearing between the drones minus the bearing seen in the image is each camera's yaw
error, which is then subtracted from its gimbal yaw command. That keeps the two cameras
parallel to within about 0.05 deg with no terrain data (see calibration.py).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from .config import ControllerConfig
from .geometry import Formation, forward_vec, right_vec, step_heading, step_toward, wrap_deg


def _profile(rate: float, remaining: float, v_max: float, acc: float, dt: float) -> float:
    """Signed rate toward `remaining` (same units/s): accelerate at `acc` up to v_max, and
    brake so it stops where `remaining` runs out."""
    if remaining == 0.0:
        return 0.0
    sgn = 1.0 if remaining > 0 else -1.0
    want = sgn * min(v_max, float(np.sqrt(2.0 * acc * abs(remaining))))
    return float(np.clip(want, rate - acc * dt, rate + acc * dt))


class Mode(str, Enum):
    IDLE = "IDLE"
    ASSEMBLING = "ASSEMBLING"
    SETTLING = "SETTLING"
    FADING_IN = "FADING_IN"
    STEREO = "STEREO"
    FADING_OUT = "FADING_OUT"
    TRANSIT = "TRANSIT"
    RECOVERING = "RECOVERING"
    LANDED = "LANDED"
    HOLD = "HOLD"
    CALIBRATING = "CALIBRATING"
    NEAR_2D = "NEAR_2D"             # 2D because the view is too near for stereo at any baseline
    ABOUT_FACE = "ABOUT_FACE"       # both drones yawing 180 deg in place; the eyes then swap drones


FORMATION_MODES = {Mode.CALIBRATING, Mode.SETTLING, Mode.FADING_IN, Mode.STEREO, Mode.FADING_OUT, Mode.TRANSIT,
                   Mode.NEAR_2D, Mode.ABOUT_FACE}
AIRBORNE_MODES = FORMATION_MODES | {Mode.ASSEMBLING, Mode.RECOVERING, Mode.HOLD}


@dataclass
class VehicleState:
    pos: np.ndarray                 # estimated position, NEU
    vel: np.ndarray                 # estimated velocity, NEU
    cam_yaw_deg: float = 0.0        # estimated camera attitude in the world frame
    cam_pitch_deg: float = 0.0
    cam_roll_deg: float = 0.0
    healthy: bool = True            # link, nav fix, battery all OK
    strobe_bearing_deg: float | None = None  # world bearing of the other drone's strobe as this
                                             # camera sees it (using its estimated attitude)


@dataclass
class PilotInput:
    v_forward: float = 0.0          # m/s, in the formation's view direction
    v_right: float = 0.0
    v_up: float = 0.0
    rotate_deg: float | None = None     # one-shot: signed rotation, + = clockwise
    baseline_m: float | None = None     # one-shot: new target baseline
    view_pitch_deg: float | None = None
    start: bool = False
    recover: bool = False
    resume: bool = False
    about_face: bool = False            # one-shot: turn 180 deg in place and swap the eyes


@dataclass
class Setpoint:
    pos: np.ndarray
    yaw_deg: float
    gimbal_yaw_deg: float           # absolute camera heading
    gimbal_pitch_deg: float
    vel: np.ndarray = field(default_factory=lambda: np.zeros(3))   # feed-forward, NEU m/s


@dataclass
class Output:
    left: Setpoint
    right: Setpoint
    mode: Mode
    stereo_alpha: float             # 0 = 2D (mono_source to both eyes), 1 = full stereo
    mono_source: str                # "L" or "R"
    formation: Formation | None
    land_now: bool = False
    events: list[str] = field(default_factory=list)
    yaw_corr_deg: tuple[float, float] = (0.0, 0.0)  # calibrated camera yaw errors (L, R)
    yaw_calibrated: bool = False
    cal_count: int = 0              # increments on each successful calibration
    view_cap_m: float = float("inf")  # baseline cap from the view (filtered); inf = none
    near_cap_m: float = float("inf")  # same at near_2d_masked_frac; below baseline_min_m -> 2D
    baseline_goal_m: float = 0.0    # min(pilot target, view cap): what the formation flies to
    speed_frac: float = 1.0         # pilot speed actually flown (1 = unlimited; < 1 = leash)
    lag_m: float = 0.0              # worst drone lag behind its slot along the direction of travel
    sighting: bool = False          # gimbals panned to sight each other (2D feed not forward)
    eyes: tuple[int, int] = (0, 1)  # which drone (0 = launched left) feeds the left, right eye
    face_count: int = 0             # increments on each completed about-face (the view changed)


def _bearing(frm: np.ndarray, to: np.ndarray) -> float:
    d = np.asarray(to, float) - np.asarray(frm, float)
    return float(np.degrees(np.arctan2(d[1], d[0])) % 360.0)


class FormationController:
    MAX_CENTER_SPEED = 6.0
    ALT_LIMITS = (30.0, 120.0)

    def __init__(self, cfg: ControllerConfig, launch_left: np.ndarray, launch_right: np.ndarray,
                 heading_deg: float = 0.0, baseline_m: float | None = None):
        self.cfg = cfg
        self.launch = (np.asarray(launch_left, float), np.asarray(launch_right, float))
        mid = (self.launch[0] + self.launch[1]) / 2.0
        b = baseline_m if baseline_m is not None else cfg.baseline_min_m
        self.formation = Formation(np.array([mid[0], mid[1], cfg.cruise_alt_m]), heading_deg % 360.0,
                                   float(np.clip(b, cfg.baseline_min_m, cfg.baseline_max_m)))
        self.mode = Mode.IDLE
        self.alpha = 0.0
        self.view_pitch = cfg.view_pitch_deg
        self.center_vel = np.zeros(3)
        self.speed_frac = 1.0
        self.lag_m = 0.0
        self._leash_on = False
        self.speed_ceiling = float("inf")
        self._ceiling_dir = np.zeros(2)
        self._v_ach = 0.0   # drones' smoothed along-track speed
        self._v_max: float | None = None   # drones' measured top speed along _ceiling_dir
        self._a_ach = 0.0   # smoothed along-track acceleration of the drones
        self._b_changing = False
        self.rotate_remaining = 0.0
        self.omega = 0.0          # current formation yaw rate in transit, deg/s (signed)
        self.b_rate = 0.0         # current baseline rate in transit, m/s (signed)
        self._prev_slots = None   # last tick's formation slots, for velocity feed-forward
        self._sighting = False
        # About-face. The controller works in eye order: eye 0 is the left eye. `eyes` maps
        # eyes to drones, and update() reorders states in and setpoints out.
        self.eyes = (0, 1)
        self.face_count = 0
        self.face_done = 0.0      # degrees turned so far in ABOUT_FACE
        self.face_rate = 0.0
        self._slot_vel = None
        self.baseline_target = self.formation.baseline_m
        self.after_fade_out: Mode = Mode.TRANSIT
        self.waypoints: list[tuple[np.ndarray, np.ndarray]] = []
        self.hold_pos: tuple[np.ndarray, np.ndarray] | None = None
        self.mono_source = "L"
        self.settle_timer = 0.0
        self.t = 0.0
        self._events: list[str] = []
        # Yaw calibration
        self.yaw_corr = np.zeros(2)
        self.yaw_calibrated = False
        self.cal_phase = "point"
        self.cal_elapsed = 0.0
        self.cal_dwell = 0.0
        self.cal_samples: tuple[list[float], list[float]] = ([], [])
        self.last_cal_t = 0.0
        self.cal_count = 0
        # Baseline cap from the view
        self.view_cap = float("inf")
        self._view_cap_meas: float | None = None
        self.near_cap = float("inf")
        self._near_cap_meas: float | None = None
        self.near_clear_s = 0.0

    # ------------------------------------------------------------------ view cap
    # Modes in which the cameras look along the (final) heading, so the measured view is the
    # one stereo will show. During calibration the gimbals pan to sight each other.
    CAP_MODES = None  # set below the class (needs Mode members)

    def set_view_cap(self, cap_m: float | None, near_cap_m: float | None = None) -> None:
        """Latest caps measured from the view (viewcap.baseline_cap) at view_cap_masked_frac
        and at near_2d_masked_frac; None = no measurement."""
        self._view_cap_meas = cap_m
        self._near_cap_meas = near_cap_m

    def _update_view_cap(self, dt: float) -> None:
        cfg = self.cfg
        if not cfg.view_cap:
            self.view_cap = float("inf")
            return
        if self.mode in self.CAP_MODES and self._near_cap_meas is not None:
            n = float(np.clip(self._near_cap_meas, 0.0, 2.0 * cfg.baseline_max_m))
            self.near_cap = n if not np.isfinite(self.near_cap) else \
                self.near_cap + (n - self.near_cap) * min(1.0, dt / cfg.near_2d_tau_s)
        if self._view_cap_meas is None or self.mode not in self.CAP_MODES:
            return  # hold the last value
        # Above twice the maximum baseline the value no longer matters; clip it so it stays readable.
        c = float(np.clip(self._view_cap_meas, cfg.baseline_min_m, 2.0 * cfg.baseline_max_m))
        if not np.isfinite(self.view_cap):
            self.view_cap = c   # first measurement
        elif c < self.view_cap:
            self.view_cap += (c - self.view_cap) * min(1.0, dt / cfg.view_cap_tau_s)
        else:
            self.view_cap = min(c, self.view_cap + cfg.view_cap_grow_rate_mps * dt)

    def too_near(self) -> bool:
        """Even the minimum baseline would leave too much of the frame beyond the limit."""
        return self.cfg.view_cap and self.cfg.near_2d and self.near_cap < self.cfg.baseline_min_m

    def _view_clear(self) -> bool:
        return self.near_cap > self.cfg.near_2d_resume_factor * self.cfg.baseline_min_m

    def _leash(self, v: np.ndarray, hs: float, states, dt: float) -> None:
        """Scale the pilot's horizontal velocity v (in place) so the formation doesn't run away
        from drones that can't keep up, and keeps them some spare speed for sideways moves."""
        cfg = self.cfg
        self.lag_m = 0.0
        moving = hs > 0.1
        if moving:
            u = v[:2] / hs
            self.lag_m = max(float(np.dot((slot - st.pos)[:2], u))
                             for st, slot in zip(states, self.formation.slots()))
            if self._v_max is not None and np.dot(u, self._ceiling_dir) < np.cos(np.radians(45)):
                self._v_max, self.speed_ceiling = None, float("inf")   # measured for another direction
            # Drones' speed along track, smoothed over 10 s: gusts (σ 1.5 m/s, τ 4 s) swing it by
            # about that much when they have little thrust to spare.
            a = min(1.0, dt / 10.0)
            prev = self._v_ach
            self._v_ach += (float(np.mean([np.dot(st.vel[:2], u) for st in states])) - self._v_ach) * a
            self._a_ach += ((self._v_ach - prev) / dt - self._a_ach) * a
        k = 1.0
        if cfg.speed_leash and moving:
            # 1. Leash: past the soft lag, scale speed down, to zero at the hard lag.
            k = float(np.clip((cfg.speed_leash_hard_m - self.lag_m)
                              / (cfg.speed_leash_hard_m - cfg.speed_leash_soft_m), 0.0, 1.0))
            # 2. Top speed: that far behind, their position controllers ask for far more than
            #    they can fly, so once their speed has levelled off it's their limit.
            if self.lag_m > cfg.speed_leash_soft_m and abs(self._a_ach) < 0.03:
                self._v_max = self._v_ach
                self._ceiling_dir = u
                self.speed_ceiling = max(0.5, cfg.speed_headroom * self._v_max)
        # 3. Baseline changes need spare speed most: at the start of one, bring the cap back to
        #    below the measured top speed and hold it until the change ends.
        changing = abs(self.baseline_goal() - self.formation.baseline_m) > cfg.view_cap_deadband_m
        if changing and not self._b_changing and self._v_max is not None:
            self.speed_ceiling = min(self.speed_ceiling, max(0.5, cfg.speed_headroom * self._v_max))
        self._b_changing = changing
        # 4. Otherwise creep back up (the wind may have dropped), re-measured if they fall behind.
        if np.isfinite(self.speed_ceiling) and not changing and self.lag_m <= cfg.speed_leash_soft_m:
            self.speed_ceiling += cfg.speed_relax_mps2 * dt
            if self.speed_ceiling >= self.MAX_CENTER_SPEED:
                self._v_max, self.speed_ceiling = None, float("inf")
        scale = k * (min(1.0, self.speed_ceiling / hs) if moving else 1.0)
        if not cfg.speed_leash:
            scale = 1.0
        v[:2] *= scale
        self.speed_frac = scale
        if not self._leash_on and scale < 0.9:
            self._leash_on = True
            self._events.append(f"{self.t:7.2f}s speed limited to {hs * scale:.1f} m/s: drones can't keep up "
                                f"({self.lag_m:.0f} m behind their slots)")
        elif self._leash_on and (scale >= 0.99 or not moving):
            self._leash_on = False
            self._events.append(f"{self.t:7.2f}s speed limit cleared")

    def baseline_goal(self) -> float:
        """The baseline the formation flies to: the pilot's target, capped by the view."""
        return float(max(self.cfg.baseline_min_m, min(self.baseline_target, self.view_cap)))

    # ------------------------------------------------------------------ helpers
    def _set_mode(self, m: Mode, why: str = "") -> None:
        if m != self.mode:
            self._events.append(f"{self.t:7.2f}s {self.mode.value} -> {m.value}" + (f" ({why})" if why else ""))
            self.mode = m
            self.settle_timer = 0.0

    def _arrived(self, why: str) -> None:
        """Formation slots reached after assembly or a maneuver: calibrate, then settle."""
        if self.cfg.calibrate:
            self.cal_phase, self.cal_elapsed, self.cal_dwell = "point", 0.0, 0.0
            self.cal_samples = ([], [])
            self._set_mode(Mode.CALIBRATING, why)
        else:
            self._set_mode(Mode.SETTLING, why)

    def _prepanning(self) -> bool:
        """Near the end of a transit that will be followed by calibration: pan the gimbals to
        their sighting angles already (the view is 2D), so sightings can start on arrival."""
        cfg = self.cfg
        if self.mode != Mode.TRANSIT or not cfg.calibrate or cfg.calib_prepan_s <= 0:
            return False
        t_rot = abs(self.rotate_remaining) / max(abs(self.omega), 1e-3) if self.rotate_remaining else 0.0
        db = abs(self.baseline_goal() - self.formation.baseline_m)
        t_b = db / max(abs(self.b_rate), 1e-3) if db > 0 else 0.0
        return max(t_rot, t_b) <= cfg.calib_prepan_s

    def _sighting_yaws(self) -> tuple[float, float]:
        h, p = (self.formation.heading_deg + self.rotate_remaining) % 360.0, self.cfg.calib_pan_deg
        return (h + p) % 360.0, (h - p) % 360.0   # left looks right, right looks left

    def _calibrate_step(self, dt: float, states) -> None:
        cfg = self.cfg
        self.cal_elapsed += dt
        # Sight only when both drones are near their slots and nearly still: on real autopilots
        # the position estimate lags truth in motion (biasing the RTK bearing), and a drone
        # far from its slot isn't abeam, so its strobe can fall outside the detection cone.
        if cfg.calib_on_move:
            # In motion, a timing error dt between position and flash biases the bearing by
            # (relative velocity across the line) * dt / B; common motion cancels.
            d = (states[1].pos - states[0].pos)[:2]
            u = d / max(np.linalg.norm(d), 1e-6)
            dv = (states[1].vel - states[0].vel)[:2]
            across = abs(dv[0] * u[1] - dv[1] * u[0])
            max_across = np.radians(cfg.calib_move_budget_deg) * np.linalg.norm(d) / max(cfg.calib_time_sync_s, 1e-6)
            quiet = across <= max_across and all(
                np.linalg.norm(st.pos - slot) <= cfg.calib_move_pos_tol_m
                for st, slot in zip(states, self.formation.slots()))
        else:
            quiet = all(np.linalg.norm(st.pos - slot) <= cfg.calib_pos_tol_m
                        and np.linalg.norm(st.vel - self.center_vel) <= cfg.calib_vel_tol_mps
                        for st, slot in zip(states, self.formation.slots()))
        if self.cal_phase == "point":
            if quiet and all(abs(wrap_deg(st.cam_yaw_deg - y)) <= cfg.calib_point_tol_deg
                             for st, y in zip(states, self._sighting_yaws())):
                self.cal_phase = "measure"
        elif self.cal_phase == "measure" and quiet:
            self.cal_dwell += dt
            for i, st in enumerate(states):
                if st.strobe_bearing_deg is not None:
                    # error = true bearing (RTK) - bearing computed with the estimated attitude
                    lag = cfg.calib_lag_s
                    o = states[1 - i]
                    expected = _bearing(st.pos + st.vel * lag, o.pos + o.vel * lag)
                    self.cal_samples[i].append(wrap_deg(expected - st.strobe_bearing_deg))
            n = [len(x) for x in self.cal_samples]
            if self.cal_dwell >= cfg.calib_dwell_s and min(n) >= cfg.calib_min_samples:
                self.yaw_corr = np.array([float(np.median(x)) for x in self.cal_samples])
                self.yaw_calibrated = True
                self.last_cal_t = self.t
                self.cal_count += 1
                self._set_mode(Mode.SETTLING, f"yaw calibrated: L {self.yaw_corr[0]:+.2f}, "
                                              f"R {self.yaw_corr[1]:+.2f} deg ({n[0]}/{n[1]} sightings)")
                return
        if self.cal_elapsed > cfg.calib_timeout_s:
            keep = "keeping previous" if self.yaw_calibrated else "uncalibrated"
            self._set_mode(Mode.SETTLING, f"yaw calibration timed out, {keep}")

    def _plan_spread(self, from_l: np.ndarray, from_r: np.ndarray) -> None:
        """Waypoints that move both drones into formation slots without crossing at equal altitude."""
        sl, sr = self.formation.slots()
        a, s = self.formation.center[2], self.cfg.assembly_alt_split_m / 2.0
        hi, lo = a + s, a - s
        self.waypoints = [
            (np.array([from_l[0], from_l[1], hi]), np.array([from_r[0], from_r[1], lo])),
            (np.array([sl[0], sl[1], hi]), np.array([sr[0], sr[1], lo])),
            (sl.copy(), sr.copy()),
        ]

    def _plan_recovery(self) -> None:
        sl, sr = self.formation.slots()
        a, s = self.formation.center[2], self.cfg.assembly_alt_split_m / 2.0
        ll, lr = self.launch
        f = self.cfg.recovery_final_alt_m
        self.waypoints = [
            (np.array([sl[0], sl[1], a + s]), np.array([sr[0], sr[1], a - s])),
            (np.array([ll[0], ll[1], a + s]), np.array([lr[0], lr[1], a - s])),
            (np.array([ll[0], ll[1], f]), np.array([lr[0], lr[1], f])),
        ]

    def _request_maneuver(self, rotate: float | None, baseline: float | None) -> bool:
        """Queue a rotation / baseline change. Returns True if it needs a fade-out."""
        cfg = self.cfg
        needs_transit = False
        if rotate:
            self.rotate_remaining += rotate
            needs_transit = True
        if baseline is not None:
            b = float(np.clip(baseline, cfg.baseline_min_m, cfg.baseline_max_m))
            self.baseline_target = b
            if abs(self.baseline_goal() - self.formation.baseline_m) > cfg.live_baseline_max_delta_m:
                needs_transit = True
        return needs_transit

    def _settled(self, states: tuple[VehicleState, VehicleState], stereo_ok: bool) -> bool:
        cfg = self.cfg
        for st, slot in zip(states, self.formation.slots()):
            if np.linalg.norm(st.pos - slot) > cfg.settle_pos_tol_m:
                return False
            if np.linalg.norm(st.vel - self.center_vel) > cfg.settle_vel_tol_mps:
                return False
        a, b = states
        # Cameras must look perpendicular to the baseline, or the epipolar lines tilt and
        # rotation-only rectification can't remove the vertical disparity.
        yaw = [st.cam_yaw_deg + c for st, c in zip(states, self.yaw_corr)]  # calibrated estimates
        for y in yaw:
            if abs(wrap_deg(y - self.formation.heading_deg)) > cfg.settle_att_tol_deg:
                return False
        att = max(abs(wrap_deg(yaw[0] - yaw[1])),
                  abs(a.cam_pitch_deg - b.cam_pitch_deg),
                  abs(a.cam_roll_deg - b.cam_roll_deg))
        return att <= cfg.settle_att_tol_deg and stereo_ok

    # ------------------------------------------------------------------ main step
    def update(self, t: float, dt: float, pilot: PilotInput,
               states: tuple[VehicleState, VehicleState], stereo_ok: bool = True) -> Output:
        """states in drone order (0 = the drone launched on the left). Output.left / .right are
        setpoints in drone order too, and Output.eyes says which drone feeds which eye."""
        e = self.eyes
        out = self._update(t, dt, pilot, (states[e[0]], states[e[1]]), stereo_ok)
        e = self.eyes           # an about-face may have just swapped them
        sp, yc = [None, None], [0.0, 0.0]
        sp[e[0]], sp[e[1]] = out.left, out.right
        yc[e[0]], yc[e[1]] = out.yaw_corr_deg
        out.left, out.right = sp
        out.yaw_corr_deg = tuple(yc)
        out.eyes, out.face_count = e, self.face_count
        return out

    def _start_about_face(self) -> bool:
        """Pilot asked for an about-face. Returns True if it needs a fade-out first."""
        if self.rotate_remaining or self.mode in (Mode.TRANSIT, Mode.FADING_OUT, Mode.ABOUT_FACE):
            return False
        self.face_done, self.face_rate = 0.0, 0.0
        if self.mode in (Mode.STEREO, Mode.FADING_IN):
            self.after_fade_out = Mode.ABOUT_FACE
            self._set_mode(Mode.FADING_OUT, "about-face requested")
        else:
            self._set_mode(Mode.ABOUT_FACE, "about-face requested")
        return True

    def _finish_about_face(self) -> None:
        """Both drones now face the other way, so the one on the left of the new view is the
        former right drone: swap the eyes (with everything kept per drone), and keep the 2D
        feed on the same drone."""
        f = self.formation
        self.formation = f.moved(heading_deg=(f.heading_deg + 180.0) % 360.0)
        self.eyes = (self.eyes[1], self.eyes[0])
        self.yaw_corr = self.yaw_corr[::-1].copy()
        self.launch = (self.launch[1], self.launch[0])
        self.mono_source = "R" if self.mono_source == "L" else "L"
        self.face_count += 1
        self.face_done, self.face_rate = 0.0, 0.0
        self._prev_slots = None
        if self.cfg.calibrate and self.cfg.about_face_recalibrate:
            self._arrived("about-face complete")
        else:
            self._set_mode(Mode.SETTLING, "about-face complete")

    def _update(self, t: float, dt: float, pilot: PilotInput,
                states: tuple[VehicleState, VehicleState], stereo_ok: bool = True) -> Output:
        self.t = t
        cfg = self.cfg
        f = self.formation
        land_now = False

        if pilot.view_pitch_deg is not None:
            self.view_pitch = float(np.clip(pilot.view_pitch_deg, *cfg.view_pitch_limits_deg))
        self._update_view_cap(dt)

        # ---- safety checks (any airborne mode except HOLD itself)
        if self.mode in AIRBORNE_MODES and self.mode != Mode.HOLD:
            sep = float(np.linalg.norm(states[0].pos - states[1].pos))
            unhealthy = [i for i, s in enumerate(states) if not s.healthy]
            if unhealthy or sep < cfg.min_separation_m:
                why = f"vehicle {'LR'[unhealthy[0]]} unhealthy" if unhealthy else f"separation {sep:.1f} m"
                hl, hr = states[0].pos.copy(), states[1].pos.copy()
                if sep < cfg.min_separation_m:
                    if hl[2] >= hr[2]:
                        hl[2] += cfg.hold_vertical_split_m
                    else:
                        hr[2] += cfg.hold_vertical_split_m
                self.hold_pos = (hl, hr)
                self.mono_source = "R" if (unhealthy and unhealthy[0] == 0) else "L"
                self.alpha = 0.0
                self.waypoints = []
                self._set_mode(Mode.HOLD, why)

        # ---- pilot commands that change mode
        if self.mode == Mode.IDLE and pilot.start:
            self._plan_spread(states[0].pos, states[1].pos)
            self._set_mode(Mode.ASSEMBLING, "start")
        elif self.mode == Mode.HOLD and pilot.resume and all(s.healthy for s in states):
            # Re-form around the current midpoint at the heading of any interrupted rotation,
            # so the slots and the gimbal heading agree.
            self.formation = f = f.moved(
                center=np.array([*((states[0].pos + states[1].pos) / 2)[:2], f.center[2]]),
                heading_deg=(f.heading_deg + self.rotate_remaining) % 360.0,
                baseline_m=self.baseline_goal())
            self.rotate_remaining = 0.0
            self._plan_spread(states[0].pos, states[1].pos)
            self.mono_source = "L"
            self._set_mode(Mode.ASSEMBLING, "resume")
        elif self.mode in FORMATION_MODES and pilot.about_face:
            self._start_about_face()
        elif self.mode in FORMATION_MODES and pilot.recover:
            self.rotate_remaining = 0.0
            self.after_fade_out = Mode.RECOVERING
            self._set_mode(Mode.FADING_OUT, "recover")
        elif (self.mode in FORMATION_MODES and self.mode != Mode.ABOUT_FACE
              and (pilot.rotate_deg or pilot.baseline_m is not None)):
            if self._request_maneuver(pilot.rotate_deg, pilot.baseline_m):
                if self.mode in (Mode.STEREO, Mode.FADING_IN):
                    self.after_fade_out = Mode.TRANSIT
                    self._set_mode(Mode.FADING_OUT, "maneuver requested")
                elif self.mode in (Mode.SETTLING, Mode.CALIBRATING, Mode.NEAR_2D):
                    self._set_mode(Mode.TRANSIT, "maneuver requested")

        # ---- virtual-vehicle translation (none during an about-face: the drones turn in place)
        if self.mode in FORMATION_MODES and self.mode != Mode.ABOUT_FACE:
            v = (forward_vec(f.heading_deg) * pilot.v_forward + right_vec(f.heading_deg) * pilot.v_right)
            hs = np.linalg.norm(v[:2])
            if hs > self.MAX_CENTER_SPEED:
                v *= self.MAX_CENTER_SPEED / hs
                hs = self.MAX_CENTER_SPEED
            self._leash(v, hs, states, dt)
            v[2] = float(np.clip(pilot.v_up, -2.0, 2.0))
            c = f.center + v * dt
            c[2] = float(np.clip(c[2], *self.ALT_LIMITS))
            self.center_vel = v
            f = f.moved(center=c)
        else:
            self.center_vel = np.zeros(3)

        # ---- mode-specific behaviour
        if self.mode == Mode.STEREO:
            # Small baseline tweaks are flown live. So is narrowing for the view cap: a
            # narrower baseline only reduces disparity, and the yaw calibration doesn't depend
            # on it (the drones move along the line between them).
            goal = self.baseline_goal()
            # The deadband stops noise from making it hunt, but at the minimum baseline go all
            # the way: the too-near check assumes the minimum is what's being flown.
            at_min = goal < cfg.baseline_min_m + cfg.view_cap_deadband_m and goal < f.baseline_m
            if (goal < f.baseline_m - cfg.view_cap_deadband_m or at_min) and self.view_cap < f.baseline_m:
                f = f.moved(baseline_m=step_toward(f.baseline_m, goal, cfg.view_cap_shrink_rate_mps * dt))
            elif goal < f.baseline_m and self.view_cap < f.baseline_m:
                pass  # within the deadband: hold
            else:
                f = f.moved(baseline_m=step_toward(f.baseline_m, goal, cfg.live_baseline_rate_mps * dt))
        elif self.mode == Mode.FADING_OUT:
            self.alpha = max(0.0, self.alpha - dt / cfg.fade_s)
            if self.alpha == 0.0:
                if self.after_fade_out == Mode.RECOVERING:
                    self._plan_recovery()
                if self.after_fade_out == Mode.CALIBRATING:
                    self._arrived("periodic yaw recalibration")
                else:
                    self._set_mode(self.after_fade_out)
        elif self.mode == Mode.ABOUT_FACE:
            # Drones hold position and yaw in place; the 2D feed shows the turn.
            left = 180.0 - self.face_done
            self.face_rate = _profile(self.face_rate, left, cfg.about_face_rate_dps, cfg.about_face_accel_dps2, dt)
            self.face_done = min(180.0, self.face_done + max(self.face_rate, 0.0) * dt)
            if self.face_done >= 180.0:
                self._finish_about_face()
                f = self.formation
        elif self.mode == Mode.TRANSIT:
            half = max(f.baseline_m / 2.0, 1.0)
            omega = min(np.degrees(cfg.transit_speed_mps / half), cfg.max_yaw_rate_dps)
            goal = self.baseline_goal()
            if cfg.transit_profile:
                # Ramp up, cruise, and brake to stop exactly on target, within the drones'
                # tangential and centripetal acceleration limits.
                omega = min(omega, np.degrees(np.sqrt(cfg.transit_centripetal_mps2 / half)))
                alpha = np.degrees(cfg.transit_accel_mps2 / half)
                self.omega = _profile(self.omega, self.rotate_remaining, omega, alpha, dt)
                h, self.rotate_remaining = step_heading(f.heading_deg, self.rotate_remaining, abs(self.omega) * dt)
                # Each drone moves half the baseline change.
                self.b_rate = _profile(self.b_rate, goal - f.baseline_m, cfg.baseline_rate_mps,
                                       2.0 * cfg.transit_accel_mps2, dt)
                b = step_toward(f.baseline_m, goal, abs(self.b_rate) * dt)
                if b == goal:
                    self.b_rate = 0.0
                if self.rotate_remaining == 0.0:
                    self.omega = 0.0
            else:
                h, self.rotate_remaining = step_heading(f.heading_deg, self.rotate_remaining, omega * dt)
                b = step_toward(f.baseline_m, goal, cfg.baseline_rate_mps * dt)
                self.omega = omega if self.rotate_remaining else 0.0   # for the gimbal pre-pan
                self.b_rate = cfg.baseline_rate_mps if b != goal else 0.0
            f = f.moved(heading_deg=h, baseline_m=b)
            if self.rotate_remaining == 0.0 and b == goal:
                self._arrived("maneuver complete")
        elif self.mode == Mode.CALIBRATING:
            self._calibrate_step(dt, states)
        elif self.mode == Mode.NEAR_2D:
            # 2D; the pilot keeps flying. Fly to the capped baseline meanwhile (stereo is off),
            # and go back to stereo once the view has been clear for a few seconds. Heading and
            # gimbals never changed, so there's nothing to settle or recalibrate: fade straight
            # in once the baseline is where it should be. (Settling would also wait for the
            # drones to stop lagging their slots, which they never do while the pilot flies.)
            goal = self.baseline_goal()
            f = f.moved(baseline_m=step_toward(f.baseline_m, goal, cfg.baseline_rate_mps * dt))
            self.near_clear_s = self.near_clear_s + dt if self._view_clear() else 0.0
            if self.near_clear_s >= cfg.near_2d_resume_s and f.baseline_m == goal:
                self._set_mode(Mode.FADING_IN, "view clear")
        elif self.mode == Mode.SETTLING and self.too_near():
            self.near_clear_s = 0.0
            self._set_mode(Mode.NEAR_2D, "view too near for stereo")
        elif self.mode == Mode.SETTLING:
            if self._settled(states, stereo_ok):
                self.settle_timer += dt
                if self.settle_timer >= cfg.settle_dwell_s:
                    self._set_mode(Mode.FADING_IN, "settled")
            else:
                self.settle_timer = 0.0
        elif self.mode == Mode.FADING_IN:
            if not stereo_ok:
                self._set_mode(Mode.SETTLING, "stereo lock lost")
            else:
                self.alpha = min(1.0, self.alpha + dt / cfg.fade_s)
                if self.alpha == 1.0:
                    self._set_mode(Mode.STEREO)
        if self.mode in (Mode.STEREO, Mode.FADING_IN) and self.too_near():
            self.after_fade_out = Mode.NEAR_2D
            self.near_clear_s = 0.0
            self._set_mode(Mode.FADING_OUT, "view too near for stereo")
        if (self.mode == Mode.STEREO and cfg.calibrate and cfg.calib_interval_s > 0
                and self.t - self.last_cal_t > cfg.calib_interval_s):
            self.after_fade_out = Mode.CALIBRATING
            self._set_mode(Mode.FADING_OUT, "yaw calibration due")
        if self.mode == Mode.STEREO and not stereo_ok:
            self.after_fade_out = Mode.TRANSIT  # zero-length transit -> straight back to settling
            self._set_mode(Mode.FADING_OUT, "stereo lock lost")

        self.formation = f

        # ---- waypoint sequences
        if self.mode in (Mode.ASSEMBLING, Mode.RECOVERING) and self.waypoints:
            wl, wr = self.waypoints[0]
            if (np.linalg.norm(states[0].pos - wl) < cfg.waypoint_tol_m
                    and np.linalg.norm(states[1].pos - wr) < cfg.waypoint_tol_m):
                self.waypoints.pop(0)
                if not self.waypoints:
                    if self.mode == Mode.ASSEMBLING:
                        self._arrived("assembled")
                    else:
                        land_now = True
                        self._set_mode(Mode.LANDED, "over launch point, handing to LAND")

        sps = self._setpoints(states)
        self._feed_forward(sps, dt)
        return Output(*sps, mode=self.mode, stereo_alpha=self.alpha, sighting=self._sighting,
                      mono_source=self.mono_source, formation=self.formation, land_now=land_now,
                      events=self._drain_events(), yaw_corr_deg=tuple(float(c) for c in self.yaw_corr),
                      yaw_calibrated=self.yaw_calibrated, cal_count=self.cal_count,
                      view_cap_m=self.view_cap, baseline_goal_m=self.baseline_goal(),
                      near_cap_m=self.near_cap, speed_frac=self.speed_frac, lag_m=self.lag_m)

    def _setpoints(self, states) -> tuple[Setpoint, Setpoint]:
        f = self.formation
        # Gimbals lead to the final heading only once the view is fully 2D. Slewing them during
        # FADING_OUT would show the pilot a partly faded, misaligned stereo pair.
        lead = self.mode not in (Mode.FADING_OUT, Mode.FADING_IN, Mode.STEREO)
        final_heading = (f.heading_deg + (self.rotate_remaining if lead else 0.0)) % 360.0
        pitch = self.view_pitch
        if self.mode == Mode.HOLD and self.hold_pos is not None:
            pl, pr = self.hold_pos
        elif self.mode in (Mode.ASSEMBLING, Mode.RECOVERING) and self.waypoints:
            pl, pr = self.waypoints[0]
        elif self.mode in (Mode.IDLE, Mode.LANDED):
            pl, pr = states[0].pos, states[1].pos
        else:
            pl, pr = f.slots()
        # Vehicles yaw with the formation; gimbals lead to the final heading during transit.
        # Gimbal yaw commands subtract each camera's calibrated yaw error, so the cameras
        # physically point where intended.
        face = self.face_done if self.mode == Mode.ABOUT_FACE else 0.0   # about-face: turn in place
        final_heading = (final_heading + face) % 360.0
        gy = [(final_heading - c) % 360.0 for c in self.yaw_corr]
        self._sighting = (self.mode == Mode.CALIBRATING and self.cal_phase in ("point", "measure")) \
            or self._prepanning()
        if self._sighting:
            gy, pitch = list(self._sighting_yaws()), 0.0
        yaw = (f.heading_deg + face) % 360.0
        return (Setpoint(np.asarray(pl, float), yaw, gy[0], pitch),
                Setpoint(np.asarray(pr, float), yaw, gy[1], pitch))

    def _feed_forward(self, sps, dt) -> None:
        """Slot velocity (finite difference) as feed-forward, so the autopilot flies the moving
        slot instead of chasing it (a P loop on position alone trails by v / Kp)."""
        slots = [sp.pos.copy() for sp in sps] if self.mode in FORMATION_MODES and self.mode != Mode.HOLD else None
        self._slot_vel = None
        if slots is not None and self._prev_slots is not None and dt > 0:
            vs = [(p - q) / dt for p, q in zip(slots, self._prev_slots)]
            if all(np.linalg.norm(v) < 20.0 for v in vs):      # not a jump (mode change, new plan)
                self._slot_vel = vs
                if self.cfg.velocity_ff:
                    for sp, v in zip(sps, vs):
                        sp.vel = v
        self._prev_slots = slots

    def _drain_events(self) -> list[str]:
        e, self._events = self._events, []
        return e


FormationController.CAP_MODES = frozenset({Mode.TRANSIT, Mode.SETTLING, Mode.FADING_IN, Mode.STEREO,
                                           Mode.FADING_OUT, Mode.NEAR_2D})
