"""Tunable parameters. Defaults are starting guesses meant to be refined in Phase 0."""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class ControllerConfig:
    # Formation
    cruise_alt_m: float = 100.0
    baseline_min_m: float = 50.0
    baseline_max_m: float = 200.0         # beyond ~200 m the stereo pipeline degrades; see docs/eval-baseline-500m.md
    view_pitch_deg: float = -3.0          # gimbal pitch while in stereo
    view_pitch_limits_deg: tuple[float, float] = (-10.0, 5.0)

    # Motion limits for the virtual vehicle / maneuvers
    transit_speed_mps: float = 8.0        # max drone speed along a rotation arc
    # About-face: both drones yaw 180 deg in place (cameras with them) and the eyes swap drones,
    # which is a 180 deg rotation without flying. Yaw rate as ArduCopter's ATC_SLEW_YAW default.
    about_face_rate_dps: float = 60.0
    about_face_accel_dps2: float = 120.0
    about_face_recalibrate: bool = True   # compass error usually depends on heading
    # R8 options, off by default (docs/maneuvers.md): ramp rotations and transit baseline
    # changes up and down within these accelerations (ArduCopter's WPNAV_ACCEL default is
    # 2.5 m/s^2) with the arc speed capped by centripetal acceleration, and send the slot
    # velocity as feed-forward with each position setpoint. On ArduCopter SITL they didn't
    # shorten maneuvers: in wind the upwind drone can't fly the arc anyway (a lagging drone
    # cutting the corner is faster), and guided-mode tracking overshot when the slots braked.
    transit_profile: bool = False
    transit_accel_mps2: float = 2.5
    transit_centripetal_mps2: float = 2.5
    velocity_ff: bool = False
    max_yaw_rate_dps: float = 30.0
    baseline_rate_mps: float = 6.0        # rate of change of B during transit
    live_baseline_rate_mps: float = 0.5   # small B tweaks allowed while in stereo
    live_baseline_max_delta_m: float = 5.0
    # Baseline cap from the view (R4): the largest B that leaves at most view_cap_masked_frac
    # of the frame beyond the comfort limit (see viewcap.py). The formation narrows live, in
    # stereo, when the cap drops below the current baseline, and widens again live (at
    # live_baseline_rate_mps) up to the pilot's target as the view opens up.
    view_cap: bool = True
    view_cap_masked_frac: float = 0.6     # tune in headset trials
    view_cap_tau_s: float = 1.0           # smoothing when the cap falls
    view_cap_grow_rate_mps: float = 1.0   # how fast the cap may rise
    view_cap_shrink_rate_mps: float = 3.0 # live narrowing rate in stereo
    view_cap_deadband_m: float = 2.0      # don't narrow for less than this
    # Too near even at the minimum baseline: when more than near_2d_masked_frac of the frame
    # would be beyond the comfort limit at baseline_min_m, stereo is pointless. Fade to 2D
    # (mode NEAR_2D) and come back once the view has been clear for near_2d_resume_s.
    near_2d: bool = True
    near_2d_masked_frac: float = 0.8
    near_2d_resume_factor: float = 1.2    # clear = cap at that fraction > factor * baseline_min_m
    near_2d_resume_s: float = 3.0
    near_2d_tau_s: float = 1.0
    # Speed leash: when a drone trails its slot by more than speed_leash_soft_m along the
    # direction of travel (headwind, weak battery, a slow autopilot), the pilot's horizontal
    # speed is scaled down, to zero at speed_leash_hard_m. So the formation moves no faster
    # than the drones can fly, and they never fall hundreds of metres behind. SITL trails a
    # steady ~15 m at 6 m/s in calm air.
    speed_leash: bool = True
    speed_leash_soft_m: float = 25.0
    speed_leash_hard_m: float = 40.0
    # The leash alone holds the drones at their top speed, leaving nothing for sideways moves
    # (live narrowing then lagged 12 m on SITL). So on engaging it also caps the formation at
    # this fraction of the drones' achieved speed, and lets the cap creep back up while they keep up.
    speed_headroom: float = 0.85
    speed_relax_mps2: float = 0.01

    # Stereo fades
    fade_s: float = 0.6

    # Settle criteria (all must hold for settle_dwell_s)
    settle_pos_tol_m: float = 2.0
    settle_vel_tol_mps: float = 0.6
    settle_att_tol_deg: float = 1.0       # estimated camera attitude difference
    settle_dwell_s: float = 1.0

    # Assembly / recovery
    assembly_alt_split_m: float = 10.0    # altitude separation while drones cross paths
    waypoint_tol_m: float = 1.5
    recovery_final_alt_m: float = 5.0     # hand over to autopilot LAND below this

    # Yaw calibration by mutual sighting (docs/yaw-calibration.md). Each gimbal pans to
    # sight the other drone's strobe; with RTK the bearing between the drones is known,
    # so the difference calibrates camera yaw without terrain data or a trusted compass.
    calibrate: bool = True
    calib_pan_deg: float = 90.0           # left camera pans right, right camera pans left
    calib_point_tol_deg: float = 0.1      # gimbal must be this close to the sighting angle
    calib_dwell_s: float = 1.0            # time spent collecting strobe bearings
    calib_min_samples: int = 5
    calib_pos_tol_m: float = 3.0          # take sightings only with each drone this close to its slot
    calib_vel_tol_mps: float = 0.5        # ... and moving this slowly (estimate lag biases the bearing)
    calib_timeout_s: float = 30.0         # give up and keep the previous calibration
    # Calibrate on the move: sight while the drones are still closing on their slots, with
    # each position extrapolated to the flash time (pos + vel * calib_lag_s; the autopilot's
    # position lags truth by about calib_lag_s). What remains is the relative motion across
    # the line between the drones times the timing error, so sight only while that's small.
    calib_on_move: bool = True
    calib_prepan_s: float = 1.0           # R8: start the sighting pan this long before transit ends
    calib_lag_s: float = 0.0
    calib_move_pos_tol_m: float = 25.0    # each drone this close to its slot (other strobe in view)
    # Bearing error from motion = (relative velocity across the line of sight) x (timing error
    # between position and flash) / B. Sight only while that stays within calib_move_budget_deg
    # for a timing error of calib_time_sync_s (1.75 m/s at 50 m, 7 m/s at 200 m).
    calib_time_sync_s: float = 0.01
    calib_move_budget_deg: float = 0.02
    calib_interval_s: float = 0.0         # >0: leave stereo to recalibrate after this long (heading drift)

    # Safety
    min_separation_m: float = 6.0         # 3D; violation -> HOLD with vertical split
    hold_vertical_split_m: float = 8.0


@dataclass
class ComfortConfig:
    """Headset viewing model. Initial values; Phase 0 headset trials should tune these."""

    ipd_m: float = 0.063
    display_hfov_deg: float = 46.0        # horizontal FOV the image occupies in the headset
    focal_distance_m: float = 2.0         # virtual image distance of the headset optics
    comfort_diopters: float = 0.5         # allowed vergence-accommodation mismatch
    max_vertical_disparity_deg: float = 0.25

    @property
    def max_crossed_disparity_deg(self) -> float:
        """Largest crossed disparity whose vergence distance stays in the comfort zone."""
        import math
        near_vergence_m = 1.0 / (1.0 / self.focal_distance_m + self.comfort_diopters)
        return math.degrees(self.ipd_m / near_vergence_m)


@dataclass
class CameraConfig:
    width: int = 480
    height: int = 270
    hfov_deg: float = 60.0


@dataclass
class SimConfig:
    dt: float = 0.02
    seed: int = 1
    # Wind (NEU, m/s) and gusts (Ornstein-Uhlenbeck, independent per drone)
    wind_mean: tuple[float, float, float] = (0.0, 6.0, 0.0)  # blowing toward east
    gust_sigma_mps: float = 1.5
    gust_tau_s: float = 4.0
    # Navigation errors
    gps_sigma_m: float = 1.0              # ~1 m non-RTK; 0.02 for RTK
    gps_tau_s: float = 60.0
    compass_bias_sigma_deg: float = 1.5
    # Gimbal errors
    gimbal_bias_sigma_deg: float = 0.3    # per-axis constant offset, per unit
    gimbal_jitter_deg: float = 0.05
    gimbal_tau_s: float = 0.15
    gimbal_rate_coupling: float = 0.01    # residual deg per deg/s of vehicle body rate
    gimbal_encoder_sigma_deg: float = 0.05  # pan-angle-dependent yaw error: std of (error at 90 deg
                                            # pan) - (error at 0 deg pan); limits calibration transfer
    compass_drift_sigma_deg: float = 0.2  # slow heading-reference wander (OU) on top of the fixed bias
    compass_drift_tau_s: float = 600.0
    # Strobe sighting (yaw calibration)
    beacon_rate_hz: float = 10.0          # strobe detections per second
    beacon_centroid_sigma_deg: float = 0.01  # per-detection angle noise (sub-pixel centroid)
    beacon_offset_sigma_m: float = 0.01   # unknown strobe-to-GPS-antenna offset, per axis
    beacon_fov_deg: float = 50.0          # strobe must be inside this cone to be detected
    # Vehicle dynamics
    max_h_speed_mps: float = 12.0
    max_v_speed_mps: float = 3.0
    max_accel_mps2: float = 4.0
    # Quadratic airframe drag, sized so full horizontal thrust (max_accel) holds this airspeed.
    # 15 m/s is typical of camera drones; ArduCopter SITL's default quad manages about 10.5
    # (--max-airspeed 10.5 to match it). The old linear drag allowed 16 m/s at any speed.
    max_airspeed_mps: float = 15.0
    # Frame sync (R6): the right video frame is captured this much earlier than the left one
    # it's paired with (constant skew plus per-frame Gaussian jitter). The ground station
    # doesn't know, and treats the pair as simultaneous.
    frame_skew_s: float = 0.0
    frame_jitter_s: float = 0.0
    launch_positions: tuple[tuple[float, float, float], tuple[float, float, float]] = (
        (0.0, -5.0, 0.0), (0.0, 5.0, 0.0))


@dataclass
class Config:
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    comfort: ComfortConfig = field(default_factory=ComfortConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    sim: SimConfig = field(default_factory=SimConfig)
