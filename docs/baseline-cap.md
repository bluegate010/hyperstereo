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

### From the stereo mask itself (live viewer)

The live viewer takes the cap from the stereo masks it already computes on the rendered
frames, as hardware would, and uses `ViewSensor` only while no fresh mask (under 2 s old)
has arrived. The HUD marks a sensor cap "(sim)". The matcher can't simply hand over its
disparities: the near field is far beyond its 80 px search range (ground under the drones
reads 400+ px at 200 m), so it shows up as unmatched pixels, and a quarter of matched
pixels near hills are false in-range matches (near ground aliasing to about 20 px). Taken
at face value, those made the cap 30–85% too wide. So `stereo_mask` returns a sample
("cap_disp") in which every pixel the finished mask covers counts as at least at the
limit, and at least the flat-ground disparity for the height above ground
(`ground_disparity`); other pixels keep their match or count as far. Masked pixels then
carry only a lower bound, so when more than *f* of the frame is masked,
`baseline_cap_masked` steps down in proportion to the masked fraction (at most to 95%
per measurement) and measures again at the new baseline.

Closing the loop offline (render, mask, cap, fly to the cap, repeat) from 200 m, against
the sensor cap measured at the baseline it settles to:

| View | f = 0.6: settles at (sensor) | f = 0.8: settles at (sensor) |
|---|---|---|
| Near hills, n 2000 | 106 (104) | 200 (249) |
| Hills ahead, n 2400 | 74 (68) | 111 (110) |
| Wall, 40 m above ground | 26 (26) | 31 (33) |
| Open, camera 8° down | 119–139, alternating (136) | 200 (323) |
| Open, n 1000 e 1000 | 200 (190) | 200 (407) |

So within 10% of the sensor cap where it binds, narrowing in steps rather than in one
measurement. The controller's filtering (below) smooths the steps. In the live viewer the
cap switches to the mask source within a second of the first mask and follows it.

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

> **Re-rendered after the sim got an airspeed limit** (quadratic drag, see
> `speed-leash.md`) and the tracker got re-anchoring. Ridge: worst frame needing the mask
> 65.4% with the cap against 74.7% without, 0 divergent frames in both, B 200 → 113 → 200 m.
> Wall (now a 3 m/s wind, set in the scenario): 2 stereo frames over 80% with the 2D
> fallback (worst 82%, 2D from 487 to 576 s), against 75 without (worst 96%). The tables
> below are from before those changes.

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

Re-rendered with the tracker's re-anchoring (added later, see below), the worst frame
needing the mask is 64.8% in the sim and 64.6% on SITL. There is 1 divergent frame on SITL
(0.11°) and none in the sim.

ArduCopter followed the live narrowing without trouble. While flying at 6 m/s, the
drones trailed their slots by a steady 15 m along track, but that happens with or without the
cap: the slots move along the heading and the separation stayed on target. There's no
uncapped SITL run; the built-in sim covers that comparison.

## Too near even at the minimum baseline: 2D fallback

Below the 50 m minimum the cap can't help. Looking at a slope from 40 m, 97–100% of the
frame is beyond the comfort limit even at 50 m, and stereo is a thin strip at best. The
same measurement gives a second number: the largest baseline that keeps the uncomfortable
part of the frame under 80% (`near_2d_masked_frac`). When that is below the minimum
baseline, the view fades to 2D.

- **NEAR_2D** (a formation mode): the view is 2D, and the pilot keeps flying and steering
  as usual. The formation flies to the capped baseline at transit speed.
- **Back to stereo** when that number has stayed above 1.2 × the minimum (60 m) for 3 s.
  It fades straight in: heading and gimbals never changed, so there's nothing to settle or
  recalibrate. (Settling would also wait for the drones to stop trailing their slots,
  which they never do while the pilot flies.)
- **Settling and fading in** switch to NEAR_2D instead of stereo if the view is already too
  near, e.g. at the end of a rotation toward a slope. A maneuver from NEAR_2D works as
  from settling.
- While the goal is within the 2 m deadband of the minimum, the formation narrows all
  the way to it, since the too-near check assumes the minimum is what's being flown.
- `--no-near-2d` stays in stereo instead.

Forward views rarely trigger it: the sky and distant mountains fill the top of the frame.
Even 2 km out at 40 m above ground the 80% figure stays at 119 m or more. It takes a
slope filling the frame or a steep downward view (−25° or more, beyond the pilot's −10°
limit).

### Result: slope flight (`scenarios/wall.json`, built-in sim, rendered)

From launch, the flight heads 288° at B = 100 m and flies 2.4 km toward a rise that ends
40 m below the drones. It then backs away while still facing the slope, flies in
again, and turns away.

| | Stay in stereo (`--no-near-2d`) | **2D fallback** |
|---|---|---|
| Stereo frames > 80% beyond the comfort limit | 85, worst 96% | **5, worst 83%** |
| Masked, worst | 98% | **89%** |
| 2D near the slope | none | 89 s (487–576 s) |
| Other stereo gaps | 19 s (the rotation) | 19 s (the rotation) |
| Divergent frames, holds | 0, 0 | 0, 0 |

On the way in, the cap had already narrowed the formation to 50 m when it switched to 2D.
Stereo came back 36 s after the pilot started backing away, still facing the slope, with
no recalibration. The 5 remaining frames are the last 5 s before the switch. The 1 s
smoothing and the coarse 48×27 sensor grid put the switch a few seconds after the true
frame crossed 80%.

On ArduCopter SITL (3× speed-up), the flight used a 3 m/s wind instead of the default
6 m/s. Flying 6 m/s into a 6 m/s headwind is beyond the SITL copter (about 10.6 m/s through the
air): it managed 4.6 m/s and fell 560 m behind its slots, never reaching the slope. The
built-in sim has no such limit, which is now a gap in the handoff.

| SITL, 3 m/s wind | Cap and 2D fallback off | **Cap + 2D fallback** |
|---|---|---|
| Stereo frames > 80% beyond the comfort limit | 198, worst 98% | **2, worst 81%** |
| 2D near the slope | none | 88 s (489–577 s), 0 holds |
| Separation vs commanded baseline | | RMS 0.7 m, worst 3.0 m |
| Divergent frames | 0 | 287, worst 0.53° → **8, worst 0.14°** with re-anchoring |

The slots held to the usual 15 m trail along track.

**The drift tracker had to change.** In two capped SITL runs, the eyes diverged by up to
0.5° after the live narrowing from 100 to 50 m near the slope. The uncapped run had no
divergence. The tracker checks yaw against depths it triangulated earlier, and adds new
points using its current estimate. Its small starting error (the calibration residual,
about 0.1°) grew from 0.2° to 0.8° as the baseline halved and the terrain came close. With
calibration alone the same flight had 17 divergent frames, worst 0.20°. Adding points less
often or not at all made it worse, and so did placing the cloud with the true camera
attitude.

The fix: the tracker re-anchors on the calibration (a new 2 s reference) whenever the
baseline has changed by more than 10% since its reference (`--track-rebase`, 0 turns it
off). Replayed with it, the SITL wall flight had 8 divergent frames, worst 0.14°, all
between the start of the narrowing and the first re-anchor. The sim wall and sim ridge
flights stayed at 0 divergent frames, and the SITL ridge had 1 (0.11°). The cost is that
any true gimbal drift since calibration is dropped at each re-anchor until tracking picks
it up again. Periodic recalibration (every 10 minutes) still bounds it.

## Limits and next steps

- **The fraction is a guess.** 60% is "no more than about the default view at 200 m".
  Headset trials should set it, perhaps as a pilot setting.
- **On hardware the measurement comes from the mask's dense matching.** Disparities
  beyond the search range read as "unmatched = near" there, which is the safe direction
  for the cap. The live viewer still uses the sim sensor, not its stereo masks.
- **Widening is slow** (0.5 m/s: about 3 minutes from 110 to 200 m). The pilot can
  always command a maneuver to widen faster, at the cost of a stereo gap.
- **The 80% threshold for 2D is a guess** too, for headset trials.
- **The drift tracker's re-anchoring is a workaround.** Better: keep depths relative to
  the baseline they were measured at, or weight old points by the depth error they carry.
- **No terrain following.** The cap narrows the stereo near hills; it does nothing about
  flying into them. `ridge.json` stops 500 m short of rising ground.

## Reproduce

```bash
python -m hyperstereo.runner scenarios/ridge.json --rtk --render --fps 1
python -m hyperstereo.runner scenarios/ridge.json --rtk --render --fps 1 --no-view-cap --out out_nocap
python -m hyperstereo.runner scenarios/ridge.json --sitl --rtk --render --fps 1   # SITL running
python -m hyperstereo.runner scenarios/wall.json --rtk --render --fps 1
python -m hyperstereo.runner scenarios/wall.json --rtk --render --fps 1 --no-near-2d --out out_stay
```
