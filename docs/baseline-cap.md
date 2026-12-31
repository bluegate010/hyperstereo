# Baseline cap from the view (R4)

A long baseline only pays off while most of the view is far away. Fly toward a ridge at
B = 200 m and the near terrain fills the frame: everything within about 16·B has to be
dimmed, and the stereo window shrinks to a strip of sky. The cap keeps the baseline
short enough for the view.

## Rule

A pixel at depth Z stays fusable up to a baseline of about

    B_i = Z × (comfort limit in camera radians)

So the largest baseline that leaves at most a fraction *f* of the frame beyond the
comfort limit is the *f*-quantile of B_i over the frame. The default is *f* = 0.6
(`view_cap_masked_frac`, to tune in headset trials). For reference, in the default view
(100 m up, camera pitched 3° down) 30–60% of the frame needs the mask at 50–200 m.

The input is disparity, not depth. With disparities d_i measured at the current
baseline B_meas (dense stereo matching gives them), B_i = lim_px × B_meas / d_i. So no
terrain data and no height above ground are needed, and the cap doesn't depend on the
current baseline, which means no feedback loop. (`hyperstereo/viewcap.py`, `baseline_cap`.)

On hardware the disparities come from the stereo mask's dense matching. In the sim,
`ViewSensor` produces the same measurement: it ray-casts a 48×27 grid from the left
camera, projects the hits into the right camera, adds 0.3 px of matching noise, and treats
anything beyond 12 km as far. A pixel that far away allows more than twice the maximum
baseline, so it can't bind. It costs about 27 ms; the runner and the live viewer measure
once a second.

## Controller

- **The goal** is the smaller of the pilot's target and the cap. The pilot's target is
  remembered, so when the view opens up the formation goes back to it.
- **Filtering.** The cap follows a falling measurement with a 1 s time constant and rises
  at most 1 m/s. It's updated only while the cameras look along the (final) heading:
  in transit, settling, fading and stereo. It's held during calibration, when the gimbals
  pan 90° to sight each other.
- **In stereo, narrowing is flown live at 3 m/s.** A narrower baseline only reduces
  disparity. The yaw calibration doesn't depend on the baseline, since the drones move
  along the line between them and the bearing each one sights doesn't change. The drift
  tracker and the mask use the measured baseline every frame. There's a 2 m deadband, so
  noise doesn't make the formation hunt.
- **Widening is flown live at the existing 0.5 m/s** for small tweaks, so the
  scale of the world changes slowly.
- **In a maneuver** (rotation or a large pilot change) the formation flies straight to
  the capped goal. The gimbals already point along the new heading in transit, so the cap
  measured then is for the new view.
- Bounds: the cap never goes below `baseline_min_m` (50 m); below that, the mask does the
  rest. `--no-view-cap` turns it off (runner and live viewer).

## Results

The `scenarios/ridge.json` flight starts at B = 200 m heading north from launch. It flies
2 km toward the hills that rise 2.5–3 km out (6 m/s), hovers, and flies back.

### Built-in sim (rendered, ground truth)

| | Without cap | **With cap** |
|---|---|---|
| Baseline | 200 m throughout | 200 → **113** m at closest, back to 200 m |
| Frame needing the mask, worst | 74.6% | **61.7%** (target 60%) |
| Frame needing the mask, closest stretch (median) | 73% | **61%** |
| Masked, worst | 79% | **67%** |
| Divergent frames (> 0.1°) | 10, worst 0.14° | **0** |
| Stereo gaps | none | **none** |
| Unmasked uncomfortable pixels, worst | 0.5% | 0.5% |

The cap followed the measurement within about 2 m (95th percentile), and the baseline followed the cap
from 2 m above it (the deadband). Narrowing ran at about 0.5 m/s here, set by how fast
the view closed in, and stereo stayed on.

The divergence result was a side effect. Without the cap, at closest approach the
drift tracker's feature matches fell from about 450 to about 120–150 per frame, with
77% of the frame masked, and 10 frames diverged. With the cap, none did.

### ArduPilot SITL

The same flight on two ArduCopter SITL instances (3× speed-up), with the cap:

| | SITL, with cap |
|---|---|
| Baseline | 200 → **113** m → 200 m |
| Frame needing the mask, worst | **62.8%** |
| Divergent frames | **0** (vertical error worst p95 0.13°) |
| Stereo | continuous from 117 s until recovery; 0 holds |
| Separation vs commanded baseline in stereo | RMS 0.9 m, worst 2.5 m |

ArduCopter followed the live narrowing without trouble. While flying at 6 m/s, the
drones trailed their slots by a steady 15 m along track, but that happens with or without the
cap: the slots move along the heading and the separation stayed on target. There's no
uncapped SITL run; the built-in sim covers that comparison.

## Limits and next steps

- **The fraction is a guess.** 60% is "no more than about the default view at 200 m".
  Headset trials should set it, perhaps as a pilot setting.
- **On hardware the measurement comes from the mask's dense matching.** Disparities
  beyond the search range read as "unmatched = near" there, which is the safe direction
  for the cap. The live viewer still uses the sim sensor, not its stereo masks.
- **Widening is slow** (0.5 m/s: about 3 minutes from 110 to 200 m). The pilot can
  always command a maneuver to widen faster, at the cost of a stereo gap.
- **No terrain following.** The cap narrows the stereo near hills; it does nothing about
  flying into them. `ridge.json` stops 500 m short of rising ground.

## Reproduce

```bash
python -m hyperstereo.runner scenarios/ridge.json --rtk --render --fps 1
python -m hyperstereo.runner scenarios/ridge.json --rtk --render --fps 1 --no-view-cap --out out_nocap
python -m hyperstereo.runner scenarios/ridge.json --sitl --rtk --render --fps 1   # SITL running
```
