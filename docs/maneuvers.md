# Faster maneuvers (R8) and calibrating on the move

A maneuver (rotation, or a baseline change beyond the live 5 m) costs stereo time:
fade out, transit, yaw calibration, settle, fade in. This round tried to shorten each part,
and checked every change on ArduCopter SITL as well as the built-in sim, because the sim's
drones are more agile and more obedient than ArduCopter.

## What's on by default

**Calibrating on the move** (`calib_on_move`, docs/yaw-calibration.md). Sightings no
longer wait for both drones to be nearly still (within 3 m of their slots, under 0.5 m/s).
They're taken as soon as each drone is within 25 m of its slot, with each position
extrapolated to the flash time (`pos + vel × calib_lag_s`). Whatever timing error is left
biases the bearing by (relative velocity across the line between the drones) × (timing
error) ÷ B; common motion cancels. So sightings count only while that stays under 0.02°
for a 10 ms timing error (`calib_move_budget_deg`, `calib_time_sync_s`): 1.75 m/s of
relative velocity at B = 50 m, 7 m/s at 200 m.

The lag to compensate was measured on SITL by fitting truth − estimate = velocity × τ
over a whole tour: ArduCopter's reported position trails SIMSTATE truth by 27–35 ms (the
two drones differ by 8 ms, inside the 10 ms budget; residual 2–3 cm RMS). The runner and
the live viewer use 30 ms with `--sitl` and 0 in the built-in sim, which has no estimate
lag. Real hardware needs its own figure, measured the same way against RTK with
timestamped strobe detections.

**Gimbal pre-pan** (`calib_prepan_s`). The gimbals start their 90° swing to the sighting
angle 1 s before the transit ends (the view is already 2D; the live viewer holds the last
forward frame as it does during calibration), so sightings can start on arrival.

## Results

Stereo gaps per maneuver, tour scenario (wind 6 m/s from the west, RTK):

| | Rotate 90° | Baseline 53 → 100 m | Rotate −180° at 100 m | Rotate 45°, B → 75 m | Total |
|---|---|---|---|---|---|
| Built-in sim, before | 11.7 s | 13.8 s | 26.2 s | 11.2 s | 62.9 s |
| **Built-in sim, now** | 11.3 s | 11.9 s | 25.5 s | 10.4 s | **59.0 s** |
| SITL, before | (during assembly) | 14.1 s | 35.8 s | 14.1 s | 64.1 s |
| **SITL, now** | (during assembly) | 12.3 s | 35.5 s | 12.7 s | **60.5 s** |

On SITL calibration after a baseline change went from 3.3 s to 1.0 s (the minimum: 10
flashes at 10 Hz). After the 180° rotation it still takes 13 s, because the upwind drone
arrives 50–65 m behind (see below).

Camera yaw difference in stereo (median per segment) stayed within the same range:
SITL −0.06 … +0.09° against −0.10 … +0.08° before; built-in sim −0.03 … +0.08°.
Rendered and scored (built-in sim tour, final defaults): 681 stereo frames (665 before),
all with lock, 0 divergent frames, vertical p95 median 0.038° (0.037° before), worst
0.126° (0.146°). Calibrating on the move costs no accuracy there.

## Tried and left off (options)

- **Acceleration-limited transit** (`--transit-profile`, `transit_accel_mps2`,
  `transit_centripetal_mps2`): rotations and baseline changes ramp up and brake to stop
  on target instead of starting and stopping at full speed, with the arc speed capped by
  centripetal acceleration.
- **Velocity feed-forward** (`--velocity-ff`): each position setpoint carries the slot's
  velocity (SET_POSITION_TARGET with velocity on ArduCopter), so the autopilot flies the
  moving slot instead of chasing it. A position-only loop trails by v / Kp: 10 m at 8 m/s
  for the sim's Kp of 0.8.

Together they cut the sim's worst lag from 4.9 to 2.3 m, but didn't shorten maneuvers
anywhere: sim total 60.3 s with ArduCopter's own limits (2.5 m/s², 10 m/s), 59.6–74.7 s
with others; SITL 66.2 s. Two reasons, both from SITL:

1. **Wind decides rotations.** With 6 m/s of wind, an 8 m/s arc needs up to 14 m/s of
   airspeed on the upwind side, and the SITL quad manages about 10.5. The upwind drone
   falls 50–65 m behind whatever the profile. A lagging drone flies straight at its slot
   and cuts the corner, which is faster than following the arc. A transit leash that
   slowed the rotation to keep both drones on their slots made the 180° maneuver 8 s
   *longer* (43.7 s), so it was removed.
2. **ArduCopter's guided mode overshot** position-plus-velocity targets when they braked:
   after a combined 45° rotation and narrowing, one drone overshot its slot by 15 m and
   settling took 6 s instead of 1.8 s.

They may pay off on an autopilot with better trajectory tracking, or in calm air, so
they're kept as options.

**Pivot rotation** (turning about one drone, so its camera's 2D view is a pure pan while
the other drone swings around) was considered but not built. The swinging drone flies a
radius of B instead of B/2, twice the distance per degree, so at the same speed limit
rotations take twice as long, and the wind problem above gets worse. The benefit is
cosmetic: it only changes the 2D feed during a transit. (About the centre, the mono
camera slides sideways while it pans: 78 m for a 90° turn at 100 m.)

## What's left in a gap

Calibration pan and sightings (about 1 s each, now overlapping the arrival), gimbal
swing back and the 1 s settle dwell (1.8 s), and the two 0.6 s fades. The rest is the
drones physically getting there, which in wind is set by airspeed.

## Reproduce

```bash
python -m hyperstereo.runner scenarios/tour.json --rtk
```
```bash
python -m hyperstereo.runner scenarios/tour.json --rtk --no-calib-move
```
```bash
python -m hyperstereo.runner scenarios/tour.json --rtk --sitl
```
