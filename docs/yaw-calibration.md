# Yaw calibration without terrain data (mutual sighting)

*Prototype in simulation, validated against ArduPilot SITL. Roadmap item R1 in [`HANDOFF.md`](HANDOFF.md).*

## Why

Yaw mismatch between the two cameras is the error that can make the pilot's eyes
diverge: a 1–2° compass or gimbal bias shifts every disparity by the same amount. Until
now the pipeline separated that offset from real parallax by predicting feature
distances from a terrain elevation model (DEM) of the flying site. That meant terrain
data had to be loaded for the site before flying.

## How it works

Each drone carries an LED strobe next to its RTK antenna. Whenever the drones arrive in
formation (after assembly or any rotation or large baseline change, while the view is
already 2D), the controller enters a new **CALIBRATING** state:

1. The left camera pans 90° right and the right camera pans 90° left, so each one sees
   the other drone's strobe.
2. Once both drones are within 25 m of their slots and their relative velocity across the
   line between them is small enough (calibrating on the move, below), then for 1 s
   (10 strobe flashes), each camera turns the strobe's pixel position into a
   world bearing using its *estimated* attitude. RTK gives the true bearing between the
   drones. The median difference is that camera's yaw error.
3. The gimbals swing back, and from then on each gimbal's yaw command subtracts its
   error, so the cameras physically point parallel.

The stereo pipeline then knows the relative yaw is about 0. The rectifier holds yaw
fixed and fits only pitch and roll, and convergence places infinity 0.25° in front of
zero disparity. **No terrain data and no trusted compass are needed.**

**Calibrating on the move** (docs/maneuvers.md): sightings no longer wait for the drones to
stop. Each position is extrapolated to the flash time (`pos + vel × calib_lag_s`; 30 ms on
ArduCopter SITL, 0 in the built-in sim), and a sighting counts only while (relative
velocity across the line between the drones) × (10 ms timing error) ÷ B stays under 0.02°.
On SITL, calibration after a baseline change now takes 1.0 s instead of 3.3 s. The older
rule (within 3 m, under 0.5 m/s) is `--no-calib-move`; the numbers just below are from it.

The gimbals pan while the drones are still closing on their slots, so calibration
overlaps with settling. In the built-in sim the drones track their slots tightly, and it
costs **at most about 1 s** per maneuver (tour gaps 12.0/24.2 s → 12.9/24.7 s). On
ArduCopter they arrive 10–30 m behind and still moving, so waiting for them to stop costs
**1.3–3.5 s** per maneuver (see the SITL section).

In the live viewer, the 2D feed holds the last forward view while the gimbals are
panned. A real ground station would freeze the frame the same way.

## What limits accuracy

The sim models each of these (`SimConfig`); `calibration.residual_sigma_deg` gives the budget.

| Error source | Model value (guess) | Per-camera yaw error, 1σ, B = 50 / 200 m |
|---|---|---|
| RTK error between the drones + unknown strobe-to-antenna offset | 2 cm per drone, 1 cm offset | 0.034° / 0.009° |
| Strobe centroid noise + gimbal jitter, averaged over 10 flashes | 0.01° + 0.05° per flash | 0.016° |
| **Gimbal pan transfer**: yaw error at 90° pan ≠ error at 0° pan | 0.05° | 0.05° |
| **Heading drift** after calibration | OU, σ 0.2°, τ 600 s | 0 at calibration, 0.09° after 60 s, 0.18° after 300 s |

Divergence depends on the difference between the two cameras, which is √2 × these values.

## Results (built-in sim, RTK, wind 6 m/s + gusts)

### Full flights, rendered and scored against ground truth

| Flight | Yaw reference | True yaw between cameras (median per stereo segment) | Stereo frames | Worst divergence | Frames diverging > 0.1° | Worst vertical p95 |
|---|---|---|---|---|---|---|
| Tour (B 50–100 m) | **calibration** | −0.05 … +0.05° | 171 | **0.03°** | **0** | 0.09° |
| Tour | DEM | −1.78 … −1.73° (corrected per frame) | 174 | 0° | 0 | 0.12° |
| Tour | none | same | 174 | 0.75° | 174 (all) | 0.11° |
| B200 (50→200 m) | **calibration** | −0.20 … +0.11° | 227 | 0.18° | 9 | 0.12° |
| B200 | DEM | −1.78 … −1.53° (corrected per frame) | 231 | 0.03° | 0 | 0.14° |
| B200 | none | same | 231 | 1.58° | 231 (all) | 0.11° |

All 9 diverging frames in the 200 m flight come from the last 50 s stereo segment.
There, heading drift took the yaw between the cameras from −0.08° just after
calibration to −0.30°. The DEM method doesn't drift, because it re-measures every frame.

### Monte Carlo, flight only (8 seeds, B200 scenario)

True yaw between the cameras while in stereo. It's smoothed over 1 s, so per-frame
jitter is excluded and only the static part convergence must get right remains.

| Case | Just after calibration, median / p95 | All stereo time, median / p95 | Stereo time over 0.25° |
|---|---|---|---|
| No calibration (compass + gimbal bias) | 1.41° / 5.69° | 1.47° / 5.70° | 92% |
| Calibration, no drift | 0.044° / 0.175° | 0.039° / 0.197° | 0% |
| Calibration, drift σ 0.2° (default) | 0.047° / 0.192° | 0.086° / 0.246° | 4.6% |
| Calibration, drift σ 0.5° | 0.072° / 0.224° | 0.173° / 0.481° | 33% |
| Calibration, gimbal pan error 0.15° | 0.086° / 0.526° | 0.136° / 0.526° | 25% |

### Long hover (5 min at 200 m, 6 seeds): periodic recalibration

| Case | Stereo time lost | Stereo time over 0.25° |
|---|---|---|
| Drift 0.2°, calibrate once | — | 12.9% |
| Drift 0.2°, recalibrate every 60 s | 7% | 5.1% |
| Drift 0.5°, calibrate once | — | 39% |
| Drift 0.5°, recalibrate every 60 s | 7% | 28% |
| Drift 0.5°, recalibrate every 30 s | 15% | 16% |

Periodic recalibration (`ControllerConfig.calib_interval_s`, off by default) helps but
is expensive. Every maneuver already recalibrates, so it only matters for long hovers.

### Static comfort sweep (6 random trials per baseline, 480×270, 60° lens)

Worst divergence over 6 trials:

| Baseline | Calibration, 60 s old | Calibration, 300 s old | DEM | None |
|---|---|---|---|---|
| 50 m | 0° | 0° | 0° | 0.23° |
| 100 m | 0.05° | 0.28° | 0° | 0.63° |
| 150 m | 0.14° | 0.39° | 0° | 0.97° |
| 200 m | 0° | 0.04° | 0.04° | 1.34° |

With calibration or the DEM, vertical error stayed at or below 0.10° and every trial had lock.

### ArduPilot SITL (two ArduCopter 4.5 instances, RTK-grade GPS noise)

The first SITL run found a problem the built-in sim couldn't show. ArduCopter lags 10–30 m
behind the formation slots after a rotation, and calibration was sighting while the
drones were still closing at about 6 m/s. The autopilot's position estimate lags the
truth in motion, which biased the RTK bearing. The other drone also sat up to about 17°
off-axis, so some flashes fell outside the detection cone (6–8 sightings instead of 10).
One calibration came out 0.17° off, and the following segment had a 0.12° divergence.

**Fix:** sightings are only taken once both drones are within 3 m of their slots and
moving under 0.5 m/s (`calib_pos_tol_m`, `calib_vel_tol_mps`), with a regression test.

| SITL tour | Sightings per calibration | Yaw between cameras (median per segment) | Worst divergence | Frames diverging > 0.1° | Worst vertical p95 | Stereo gaps |
|---|---|---|---|---|---|---|
| Before the fix | 6–10 | −0.17 … +0.03° | 0.12° | 1 | 0.10° | 12.9, 34.0, 12.2 s |
| **After the fix** | **10 every time** | −0.10 … +0.09° | **0.025°** | **0** | 0.12° | 14.2, 37.5, 13.5 s |

- **Fault scenario on SITL:** HOLD, resume, recalibration (10/10 sightings), stereo,
  landed.
- **Built-in sim Monte Carlo after the fix** (8 seeds, B200): unchanged within noise (4.9%
  of stereo time over 0.25°, against 4.6% before), for about 2% less stereo time.
- **Not exercised:** SITL has no gimbal or camera, so the gimbal and strobe sightings
  still come from the same simulated models. What SITL validates is calibration
  against real ArduCopter position estimates, lag and dynamics.

### Bugs found and fixed along the way

- **Runaway rectifier yaw (affected every mode).** Vertical residuals barely constrain
  yaw, so at 200 m one frame fitted −69° of yaw and still passed the lock checks.
  Smoothing then decayed it over 8 frames, with up to 14° vertical error and 7°
  divergence in DEM mode. The rectifier now rejects any fitted angle above 5°.
- **Stale smoothing after 2D.** The rectifier's smoothing carried over estimates from 2D
  frames (gimbals panned or slewing) into the first stereo frame. It now resets whenever
  the view is fully 2D.

## Drift tracker (calibration + image tracking, now the default)

`hyperstereo/drift.py`, `--yaw-ref track`. Calibration fixes the yaw at one moment; the
tracker holds it there for the rest of the stereo segment:

1. For the first 2 s after a calibration, convergence trusts the calibration. Every
   frame's matched features are triangulated (disparity → depth, placed in the world with
   the RTK pose) into a point cloud: a small terrain model built from the stereo pair, no
   terrain data needed. Using several frames averages out per-frame gimbal jitter, which
   a single reference frame would lock in.
2. After that, the cloud plus the current RTK poses predicts every feature's disparity.
   The weighted median of (observed − predicted) is the yaw that has appeared since
   calibration, and it's corrected as a rotation. This is the DEM method's estimator,
   with the cloud as its depth source.
3. The tracked yaw is fed back into the rectifier, so pitch and roll are fitted with
   the right yaw. Without this feedback, fitting pitch and roll with yaw held at 0
   doubled the error the tracker inherits.
4. When fewer than half the features find a cloud point (the view has moved on), the
   current frame's points are added to the cloud.

It can't remove the calibration residual: the cloud is built assuming that alignment, so
the tracker holds it. In a controlled test the inherited error is about 1× the
reference error, the theoretical floor. Because of that, tracked frames keep the
calibration's 0.25° infinity margin.

| Flight (built-in sim, rendered, ground truth) | Calibration only | **Calibration + tracker** |
|---|---|---|
| Tour, B 50–100 m | worst 0.03°, 0 frames > 0.1° | **worst 0.002°, 0 frames** |
| B200 (50→200 m) | worst 0.18°, 9 frames > 0.1° | **worst 0°, 0 frames** |
| 5-min hover at 200 m, drift σ 0.2° | worst 0.074°, 0 frames | **worst 0°, 0 frames** |
| 5-min hover at 200 m, drift σ 0.5° | worst 0.19°, 3 frames | **worst 0.037°, 0 frames** |

Vertical error is unchanged (worst p95 0.11–0.13° in all cases), and every stereo frame had
lock. Unmasked uncomfortable parallax also dropped slightly (hover medians 4.4% → 3.1% at
drift 0.2°), because infinity is placed more accurately. In the 0.5° drift hover the true yaw
between the cameras wandered up to about 1°, and the tracker followed it. Calibration
alone survived that only because the feature-based safety cap had distant mountains in
view.

(The built-in sim rows used a 5 s reference window; with the 2 s default they're unchanged:
hover at drift 0.5° worst 0.038°, B200 worst 0°.)

### Tracker on ArduPilot SITL

Each SITL flight was rendered once with the tracker, then re-rendered from the saved flight
with calibration only (`--replay`), so both rows are the identical flight.

| SITL flight | Calibration only | Calibration + tracker, 5 s reference | **Calibration + tracker, 2 s reference (default)** |
|---|---|---|---|
| Tour, default drift | worst 0.004°, 0 frames > 0.1° | worst 0°, 0 frames | — |
| B200, drift σ 0.5° (2.5× the guess) | worst 0.60°, 39 of 244 frames | worst 0.13°, 11 frames | **worst 0.13°, 3 frames** |

Vertical error was unchanged (worst p95 0.11–0.14°), and every stereo frame had lock.

The remaining frames are all in the last stereo segment of the heavy-drift flight. The
right camera's heading had wandered about 0.8° since the previous calibration (about 2.8σ
even for this drift setting). The calibration that followed left −0.16° between the
cameras, and drift continued during the reference window. The tracker holds whatever
error the cloud was built with, so it held about −0.25°, just past the 0.25° margin. A
shorter reference window inherits less drift: 11 → 3 frames, now the default. The
worst frame (0.13°) is the first frame after that calibration, before tracking starts.

So with the tracker the limit is the calibration residual plus drift during the
reference window, not drift over the whole segment. Rarely, with very fast drift, that
can still exceed the margin by about 0.1°.

**Re-anchoring after baseline changes (added with the 2D fallback).** Narrowing live
from 100 to 50 m toward a slope on SITL, the tracker's error grew from about 0.1° to 0.8°
(287 divergent frames, worst 0.53°). It re-uses depths measured at the wider baseline and
adds points using its own estimate. It now starts a new reference whenever the baseline has
changed by 10% (`--track-rebase`): 8 frames, worst 0.14°. Details in `baseline-cap.md`.

Not yet exercised: views with few distant features (sky plus nearby ground only), where
the cloud covers less of the frame.

## Conclusions

1. **Terrain data is no longer required.** With RTK, a strobe on each drone and a
   repeatable gimbal, calibration matches the DEM method at 50–100 m: 0 divergent frames
   in the tour, worst 0.03°.
2. **Heading drift between calibrations is handled by the drift tracker.** Calibration
   alone allowed small divergences at 200 m (up to 0.18°). With the tracker there are none
   in any flight, even at 2.5× the guessed drift rate. Real drift rates are still unknown,
   but the system no longer depends on them being small.
3. **Hardware requirements:**
   - RTK on both drones (relative position to about 3 cm).
   - Gimbal yaw repeatability between 0° and 90° pan of 0.05° or better. At 0.15°, 25%
     of stereo time exceeds the margin.
   - A strobe within about 1 cm of the antenna, or a measured offset.
4. **Without RTK, calibration is worse than useless.** 1 m GPS makes the bearing between
   the drones uncertain by about 2° at 50 m. The runner warns about it, and the live
   viewer turns calibration off without `--rtk`.

## Next steps

- **Port the tracker to the real-time path** (companion computer), and test it on views
  with few distant features.
- **Measure real drift and gimbal pan repeatability early (Phase 2).** One drone, a
  strobe on a surveyed ground point, repeated sightings at 0° and 90° pan over 10 minutes.
- **Calibrate on the move.** Done (docs/maneuvers.md). Was: waiting for the drones to stop cost 1.3–3.5 s per maneuver on
  ArduCopter. With time-synchronised position and video (and position-estimate lag
  compensated), sightings could be taken during the final approach instead.
- **Make the infinity margin adaptive.** Grow it with time since calibration (from
  `residual_sigma_deg`) instead of using a fixed 0.25°.

## Reproduce

```bash
python -m hyperstereo.runner scenarios/tour.json --rtk --render --fps 1
```
```bash
python -m hyperstereo.runner scenarios/hover200.json --rtk --render --fps 1 --compass-drift 0.5 --yaw-ref calib
```
```bash
python -m hyperstereo.runner scenarios/tour.json --rtk --render --fps 1 --no-calib --yaw-ref dem
```
```bash
python -m hyperstereo.runner scenarios/b200.json --rtk --render --fps 1
```
```bash
python -m hyperstereo.runner scenarios/tour.json --sitl --rtk --render --fps 1
```
```bash
python -m hyperstereo.sweep --yaw-ref calib --baselines 50,100,150,200 --hfovs 60 --width 480 --height 270 --trials 6
```

`--yaw-ref` is `track` (default: calibration plus drift tracker), `calib`, `dem` or
`none`; `--no-calib` skips the CALIBRATING step; `--compass-drift` sets the heading drift
σ; the sweep (static, so no tracking) takes `calib`, `dem` or `none`, and its
`--calib-age` sets seconds since calibration. A long hover renders on one core, because
each calibration segment stays on one worker so the tracker keeps its state.
