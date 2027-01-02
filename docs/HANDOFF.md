# Handoff: hyperstereo FPV

*Status as of branch `phase0-sim`, December 2026. Last updated after the yaw-calibration prototype (R1).*

## 1. What this project is

Two quadcopters fly side by side, and each one feeds one eye of an FPV headset. Because
the cameras are 50–200 m apart instead of 63 mm, the world looks 800–3,200× smaller:
mountains look like a tabletop model. The pilot flies an imaginary point midway between
the drones (the "virtual vehicle"), sets the distance between them (the baseline, B), and
rotates the pair to look in a new direction. GPS position hold handles wind. The idea comes
from [xkcd 941](https://xkcd.com/941/).

The project plan has six phases:

| Phase | Goal | Status |
|---|---|---|
| 0. Simulation | Controller, stereo pipeline, comfort limits, all in sim | **Mostly done** (see §3) |
| 1. Ground stereo rig + raw recording | Two tripod cameras about 50 m apart, real images through the pipeline | Not started |
| 2. Single drone | Gimbal, camera, video link, onboard recording | Not started |
| 3. Formation, no video | Two real drones flying the controller | Not started (validated against ArduPilot SITL) |
| 4. Integration at B = 50 m | Full system, 10+ min comfortable viewing | Not started |
| 5. Extend to the maximum baseline | Now 200 m | Not started |
| 6. Pilot-facing recording | Export rectified 3D video | Not started |

## 2. Decisions made so far

| Decision | Choice | Why / where |
|---|---|---|
| Rotation | Fade to 2D, fly an arc around the center, settle, fade back to stereo | Separation never drops below B during the turn; the pilot never sees a misaligned pair |
| 2D source during maneuvers | Fixed: left camera (right camera if the left drone has faulted) | Simplest; revisit once a headset is in the loop |
| Baseline range | **50–200 m** (`ControllerConfig.baseline_max_m`) | Raised from 100 m. 500 m was evaluated and rejected for now: `docs/eval-baseline-500m.md` |
| Baseline changes | ≤5 m flown live in stereo; larger ones go through the fade/transit/settle sequence | `live_baseline_max_delta_m` |
| Recording | Raw per-drone recording early (Phase 1) as a dev tool; pilot-facing 3D export last (Phase 6) | |
| Flight stack | ArduPilot (ArduCopter 4.5), GUIDED-mode position targets over MAVLink | `hyperstereo/sitl.py` |

## 3. What exists (Phase 0)

### Code map

| Path | Purpose |
|---|---|
| `hyperstereo/controller.py` | Formation controller and state machine: IDLE → ASSEMBLING → CALIBRATING → SETTLING → FADING_IN → STEREO ⇄ FADING_OUT → TRANSIT → CALIBRATING, plus RECOVERING → LANDED and the HOLD failsafe. Pure logic, no I/O. |
| `hyperstereo/geometry.py` | Frames (NEU metres, compass headings) and formation slot math |
| `hyperstereo/config.py` | Every tunable value: controller, comfort model, camera, simulator |
| `hyperstereo/calibration.py` | Yaw calibration by mutual strobe sighting: measurement model and error budget |
| `hyperstereo/drift.py` | Heading-drift tracker: point cloud from the stereo pair after each calibration keeps yaw locked |
| `hyperstereo/sim.py` | Built-in multirotor and gimbal sim: wind, gusts, GPS drift, compass bias and drift, gimbal bias, lag, jitter and pan error, strobe sightings |
| `hyperstereo/sitl.py` | The same backend interface, driving two ArduCopter SITL instances |
| `hyperstereo/terrain.py` | Procedural landscape and CPU raymarcher (images plus true depth) |
| `hyperstereo/stereo.py` | Feature rectifier, convergence, ground mask (from stereo disparity, or flat ground), side-by-side composition, ground-truth comfort metrics |
| `hyperstereo/viewcap.py` | Baseline cap from the view (R4) and the sim depth sensor that feeds it |
| `hyperstereo/runner.py` | Runs a scripted scenario, with optional rendered 3D video and scoring |
| `hyperstereo/sweep.py` | Comfort sweeps across baseline, lens and altitude |
| `hyperstereo/live.py` + `hyperstereo/viewer/` | Real-time viewer: Python server plus a three.js browser page (gamepad or keyboard) |
| `scenarios/*.json` | `tour`, `fault`, `sitl_short`, `b500`, `b200`, `hover200`, `ridge`, `wall`, `climb` |
| `scripts/start_sitl.sh` | Starts two SITL instances (TCP 5760 for left, 5770 for right) |
| `tests/` | 28 tests: controller, calibration, drift tracker, stereo pipeline, live server |
| `docs/eval-baseline-500m.md` | Long-baseline evaluation |
| `docs/yaw-calibration.md` | Yaw calibration without terrain data: design and results |
| `docs/frame-sync.md` | Timing skew between the two video streams (R6) |
| `docs/maneuvers.md` | Faster maneuvers (R8) and calibrating on the move |
| `docs/about-face.md` | 180° turns in place with the eyes swapped between drones |

How to run everything is in `README.md`.

### Validated results

- **Built-in sim, tour scenario** (wind 6 m/s plus gusts, 1 m GPS noise): 4 maneuvers, no
  holds, landed. Over the whole flight: vertical misalignment median 0.05°, divergence 0°,
  every frame shown in stereo had image lock.
- **ArduPilot SITL (two real ArduCopter instances):**
  - Tour: 4 maneuvers, no holds, landed by LAND mode.
  - Stereo: worst vertical error 0.10°, worst divergence 0.03°.
  - Fault scenario: HOLD, resume at the interrupted heading, back to stereo, landed.
  - With yaw calibration (`--rtk`, no terrain data): tour has 0 divergent frames
    (worst 0.025°); fault scenario recalibrates after resume.
- **Real-time viewer:** launch, assembly, stereo, rotation, fault/HOLD/resume, reset, and
  all view modes (SBS, anaglyph, 2D, cross-eyed) were tested in headless Chromium.
  **It hasn't been tested with a physical gamepad, a GPU or a headset.**

### Key findings (details in README "Phase 0 findings")

1. **Yaw mismatch is the dangerous error.** Compass and gimbal yaw bias (1–2°) can make
   the eyes diverge. The current fix needs no terrain data: after every maneuver the
   cameras sight each other's strobes, and the RTK bearing between the drones calibrates
   each camera's yaw (`docs/yaw-calibration.md`). The earlier DEM method is still
   available (`--yaw-ref dem`).
2. **Vertical alignment is easy.** Feature-based rectification takes vertical error
   below 0.06°.
3. **Near ground limits the usable frame.** Anything nearer than about 12–16 × B must be
   masked, which is 30–50% of the frame at 50–100 m.
4. **Real ArduCopter is slower than the sim.** Assembly takes 65–95 s; a 180° rotation
   at 100 m leaves a 34 s gap with no stereo.
5. **At 200 m the pipeline was marginal:** up to 9% unmasked uncomfortable parallax and up
   to 0.28° divergence. The drift tracker (R1b) and the stereo mask (R2) now bring this to
   0.07% unmasked and 0 divergent frames in sim and on SITL, except under very fast heading
   drift. At 500 m it fails (`docs/eval-baseline-500m.md`).

## 4. Known gaps and caveats

| Gap | Impact | Fix (see roadmap) |
|---|---|---|
| Sim airspeed (15 m/s) is a typical figure | No airframe chosen yet; SITL's quad is 10.5 m/s | Set `max_airspeed_mps` from the real drone |
| Drift tracker runs only in the offline pipeline | Not in the live viewer or a real-time path yet; untested on views with few distant features | Port to companion computer |
| Calibration needs RTK and gimbal yaw repeatability ≤0.05° between 0° and 90° pan | Without them calibration is worse than none | Hardware selection |
| Calibration in motion assumes a known position lag and ~10 ms timing | 30 ms measured on SITL; real hardware needs its own figure, and strobe detections need timestamps | Measure in Phase 2 |
| Rotations in wind are limited by the upwind drone's airspeed | A flown 180° turn at 100 m still takes 35 s on SITL in 6 m/s wind (an about-face takes 8.4 s) | Choose the rotation direction, or slower arcs only upwind |
| Stereo mask validated only on rendered terrain | Real video (noise, blur, exposure mismatch, water, moving trees) may match worse; the "textured but unmatched = near" rule needs checking on footage | Phase 2 |
| Live viewer needs a fast browser for the stereo mask | Masks arrive after one round trip (readback + 37 ms matching). In headless software GL (~6 fps) the round trip was ~1 s and the flat-ground fallback showed 44% of the time | Test on a real GPU; a GPU-side matcher if needed |
| Baseline cap fraction (60% of the frame) is a guess | Sets how far the formation narrows near terrain | Headset trials; maybe a pilot setting |
| View cap in the batch runner comes from a sim depth sensor | The live viewer takes it from its own stereo masks (`baseline_cap_masked`); the runner still uses `ViewSensor`, which is faster for long flights | Companion computer |
| No terrain following | Flying at a fixed height toward rising ground would hit it; the cap only narrows the stereo | Terrain-following altitude from a rangefinder |
| Comfort limits are model guesses (3.6° crossed-disparity limit, 0.25° vertical) | Every comfort number depends on them | R0 |
| SITL has no gimbal; `GimbalModel` stands in | Real gimbal behaviour unvalidated | Phase 2 |
| Synthetic terrain, haze and textures | Feature matching on real imagery is untested | Phase 1 |
| `phase0-sim` is the repo's only and default branch | There's no `main` for pull requests | Rename or create `main` |

## 5. Roadmap

### Next up (finish Phase 0)

- **R0. Headset and gamepad trials.**
  1. Run `python -m hyperstereo.live` on a machine with a GPU, an SBS headset and a gamepad.
  2. Rate comfort per baseline in `out/sweep/results.csv` (regenerate it with `python -m hyperstereo.sweep`).
  3. Tune `ComfortConfig` to match.

  Questions to answer:
  - Is 200 m comfortable?
  - Is the ground mask acceptable, or should the stereo be letterboxed?
  - What camera pitch is preferred?
  - Is a fixed 2D source during maneuvers OK?
- **R1. Remove the terrain-data dependency: the drones sight each other. Done in sim and
  validated against ArduPilot SITL.**
  A CALIBRATING state after every maneuver pans each gimbal to sight the other drone's
  strobe and cancels each camera's yaw error. It costs at most about 1 s per maneuver.
  - Tour: 0 divergent frames, worst 0.03°, the same as the DEM method.
  - 200 m: up to 0.18° in a few frames, from heading drift late in a long segment.
    The drift tracker (R1b) removes these.

  Details: `docs/yaw-calibration.md`. Backup: dual-antenna GNSS heading (ArduPilot "GPS for yaw").
- **R1b. Drift tracker from the stereo pair. Done in sim and on SITL** (`hyperstereo/drift.py`,
  default `--yaw-ref track`). For 2 s after each calibration, features are triangulated
  into a point cloud. After that, the cloud predicts each feature's disparity, and the
  offset gives the heading drift. Result: 0 divergent frames in every flight, including a
  5-minute hover at 2.5× the guessed drift rate (was up to 0.19°). On SITL at that drift
  rate: 3 of 244 frames over 0.1° (worst 0.13°), against 39 (worst 0.60°) with calibration
  alone, on the same flight. What's left is the calibration residual plus drift during the
  2 s reference window. No periodic recalibration is needed.
- **R2. Mask from the stereo pair's own depth. Done in sim, checked on SITL flights**
  (`stereo_mask`, default `--mask stereo`). Dense SGBM matching on the aligned pair, plus
  rules for unmatched ground, image edges and downward-closed columns. Unmasked
  uncomfortable pixels: worst 0.07% of the frame on SITL flights (flat-ground mask 2.3%);
  ≤0.9% with the terrain 60 m above or 18 m below launch (flat-ground mask up to 52%). Costs
  about 3.5% of the frame in extra dimming, and 18.5 ms per 480×270 frame on one CPU core.
  Details: `docs/ground-mask.md`. On hardware: the Jetson's stereo engine.
- **R3. Height above ground from a downward rangefinder.** Now only matters for the
  flat-ground fallback (sky edges, textureless areas) and for safety; the stereo mask
  doesn't use height.
- **R4. Baseline cap based on the view. Done in sim, checked on SITL** (`hyperstereo/viewcap.py`,
  on by default, `--no-view-cap`). Caps B at the value that leaves at most 60% of the frame
  beyond the comfort limit, from measured disparities (no terrain data). In stereo it
  narrows live at 3 m/s; it widens back live at 0.5 m/s to the pilot's target as the view opens
  up. Ridge flight at 200 m: the worst frame needing the mask fell from 75% to 62%, B went
  200 → 113 → 200 m with no stereo gap, and divergent frames fell from 10 to 0. When even
  50 m would leave over 80% of the frame beyond the limit, it fades to 2D (`NEAR_2D`) and
  returns once the view has been clear for 3 s. On a slope flight, stereo frames over 80%
  uncomfortable fell from 85 to 5 (sim) and from 198 to 2 (SITL). The SITL run showed the
  drift tracker building up a yaw bias after the live narrowing (up to 0.53°). It now
  re-anchors on the calibration whenever the baseline changes by 10%: worst 0.14°.
  Details: `docs/baseline-cap.md`.
- **Speed leash. Done, checked on SITL** (on by default, `--no-speed-leash`). When a drone
  trails its slot by more than 25 m along the direction of travel (headwind, weak battery),
  the formation slows, to a stop at 40 m. It also measures the drones' top speed (10 s
  averages, taken only while they trail and hold steady) and caps the formation at 85% of
  it, held through baseline changes and relaxing at 0.01 m/s² once they keep up, so they
  keep spare speed for sideways moves. The HUD shows `SPEED n%`. SITL, 6 m/s into a 6 m/s
  wind: the drones fell 559 m behind before, now at most 29 m; separation error in stereo was up
  to 48 m before, now 1.7 m. Into the wind they fly 4.4 m/s (4.6 m/s flat out). The
  built-in sim now has an airspeed limit (quadratic drag; 15 m/s default, `--max-airspeed
  10.5` to match SITL) and shows the same failure and fix. Sim results quoted elsewhere
  predate this change unless noted; the tour, ridge and wall flights were re-rendered.
  Details: `docs/speed-leash.md`.

### Pipeline improvements

- **R5.** Rectifier for wide parallax: weight distant features, and reject matches whose
  disparity doesn't fit their depth. Needed for 200 m.
- **R6.** Done (docs/frame-sync.md): a skew of up to 100 ms between the streams (or 50 ms
  of jitter) is indistinguishable from perfect sync; 300 ms adds 0.01° of vertical error
  while climbing. Pairing the latest frame from each stream is enough.
- **R7.** Done: the live viewer runs the feature rectifier on the raw rendered right view,
  draws the right eye with its correction, and fades to 2D on lost lock (J knocks the
  gimbal to test it). Its frame rate is the mask's (about 10 Hz on a GPU), so lock is
  judged at that rate.
- **R8.** Done (docs/maneuvers.md): calibrating on the move plus a gimbal pre-pan cut the
  tour's stereo gaps by 4 s in the sim and 3.6 s on SITL. Acceleration-limited transit and
  velocity feed-forward were tried and left as options: on SITL they didn't help (wind
  limits the upwind drone; guided mode overshot). Pivot rotation was considered and not
  built: twice the distance per degree for a cosmetic 2D benefit.
- **About-face.** Done (docs/about-face.md): both drones yaw 180° in place and the eyes swap
  drones. 8.4 s per 180° in the sim and on SITL, against 25–35 s flown. Pilot-triggered only
  (B / left stick click); large rotations still fly the arc.

### Toward hardware (Phases 1–3)

- **Phase 1:** two tripod cameras on a known baseline, with GPS-timestamped recording.
  Run the offline pipeline (`stereo.py`) on real footage, and replay recordings through
  the rectifier.
- **Phase 2:** one drone with a 3-axis gimbal, a global-shutter camera, a digital video link and
  onboard raw recording. Validate `GimbalModel` assumptions (bias, lag, jitter).
  **Measure what yaw calibration depends on**: sight a strobe on a surveyed ground
  point repeatedly at 0° and 90° pan over about 10 minutes, to get pan repeatability and
  heading drift.
- **Phase 3:** two drones with RTK and strobes, flying `controller.py` through the
  `sitl.py` MAVLink path pointed at real vehicles. Test failsafes and wind.

Indicative hardware per drone: an ArduPilot-capable quad (X500 class), RTK GNSS, a 3-axis
gimbal, a global-shutter camera, a digital video link and an LED strobe. On the ground: an
RTK base station, a laptop or Jetson ground station, and an SBS headset.

### Regulatory and operations (US)

- Flying two drones with one pilot needs a Part 107.35 waiver.
- Part 107.31 visual line of sight: at 200 m the drones are 100 m either side of the pilot,
  so plan on a visual observer.
- Keep within 400 ft (about 120 m) above ground.

## 6. Environment notes

- **Python:** 3.10+. `pip install numpy scipy opencv-python-headless pymavlink aiohttp pytest`.
- **ArduPilot SITL** (for `--sitl`):
  ```bash
  git clone --branch Copter-4.5 --recursive https://github.com/ArduPilot/ardupilot
  ```
  ```bash
  pip install dronecan empy==3.3.4 future pexpect
  ```
  ```bash
  cd ardupilot && ./waf configure --board sitl && ./waf copter
  ```
  Then `ARDUPILOT=... scripts/start_sitl.sh 3` (3× speed).
- **Cloud sessions:** a personal Claude Code environment named "hyperstereo" has a setup
  script that installs the Python dependencies. It doesn't build ArduPilot (about 6 min).
- **Rendering** is CPU-only and slow (about 1–3 s per frame). Use `--fps 1` or `2` for
  scenario videos.
- **Generated outputs** go to `out/`, which git ignores. Regenerate them with the README
  commands.
