# Ground mask from the stereo pair (R2)

Anything too near the cameras has more crossed parallax than the eyes can fuse
(3.6° in the default comfort model) and has to be dimmed out. The old mask assumed flat
ground at the drones' height above launch and dimmed everything below a fixed
elevation angle. That's wrong whenever the ground isn't flat or isn't at launch height:
hills that rise above the line go unmasked, and valleys get dimmed for nothing.

`stereo_mask` (in `hyperstereo/stereo.py`) measures instead. It needs no terrain data
and no height above ground. It's the default in the offline pipeline (`--mask stereo`;
`--mask flat` for the old one).

## How it works

Once convergence is known (calibration plus drift tracker), the aligned right image has
horizontal epipolar lines, so dense matching applies directly.

1. **Dense disparity.** OpenCV semi-global matching (SGBM, 3-way), search range −16 to
   +80 px. A pixel is masked where its displayed disparity (disparity − convergence shift)
   exceeds the comfort limit minus a 0.15° margin.
2. **Which matches to trust.**
   - Matching only uses horizontal detail, so pixels with too little of it (sky, which
     has only a vertical gradient) are not trusted. Neither are pixels whose match would
     fall in the warp's empty border.
   - Textured ground that still finds no match is treated as near. Out-of-range (too
     near) ground is the usual reason far terrain fails to match. This applies only to
     solid patches (7×7 opening).
   - Looking up a column of terrain, things only get farther. So an unmatched patch with
     a solid run of far matches below it is an occlusion or skyline, not near ground,
     and isn't masked.
   - Anything left with no answer takes the flat-ground mask.
3. **Image edges.** The left 80 columns can't search the full disparity range, and SGBM
   leaves the right 16 unmatched. There, a row is masked if at least 30% of the next 64
   measured columns are masked.
4. **Feature seeds.** Sparse feature matches from the rectifier have no range limit. Any
   whose displayed disparity is over the limit seeds the mask.
5. **Downward-closed columns.** For a camera above a heightfield with little roll,
   moving down an image column hits nearer ground, so once a pixel needs masking,
   everything below it does too. Only a masked run of at least 9 rows starts this, so a
   stray false match can't mask the rest of its column.
6. Then the mask grows by 4 px, gets a 3 px soft edge, and is moved by the boundary
   disparity for the right eye.

At 480×270 it costs 18.5 ms per frame on one core (Python plus OpenCV on the CPU).
On hardware this would be the Jetson's hardware stereo engine at the camera resolution.

## Scoring

The ground-truth metrics now include an oracle: `needed_frac` (pixels whose true
displayed disparity exceeds the limit), `missed_frac` (needed but not masked, as a
fraction of the frame) and `overmask_frac` (masked but comfortable, view lost for
nothing).

## Results

### Static scenes

These scenes are rendered views at 100 m above launch with calibrated convergence:
four headings, B = 50, 100 and 200 m.

| | Flat-ground mask | **Stereo mask** |
|---|---|---|
| Missed, mean | 2.9% | **0.02%** |
| Missed, worst | 9.4% | **0.16%** |
| Over-masked, mean | 0.4% | 3.7% |

### Terrain not at launch height

The drones are at launch + 100 m. The mask can only use height above launch.

| Ground under the drones | Missed, flat-ground mask | **Missed, stereo mask** | Over-masked, stereo |
|---|---|---|---|
| 18 m below launch, B 100/200 | 0–29% | **≤0.4%** | 1–5% |
| 60 m above launch (40 m true height), B 100/200 | 0.1–52% | **≤0.9%, one view 3.4%** | 0.2–4% |

The 3.4% case is a view straight into a mountain wall from 40 m with B = 200 m, where
100% of the frame is uncomfortable. That view shouldn't be in stereo at all (see next
steps).

### Whole SITL flights

These are identical flights, re-rendered with `--replay` and the drift tracker on.

| SITL flight | Mask | Masked (median) | Needed (median) | Missed median / worst | Over-masked median / worst |
|---|---|---|---|---|---|
| Tour, B 50–100 m | flat | 40.3% | 40.2% | 0.26% / 1.2% | 0.9% / 1.8% |
| Tour, B 50–100 m | **stereo** | 44.0% | 40.2% | **0% / 0.06%** | 3.3% / 8.3% |
| 50→200 m, drift σ 0.5° | flat | 31.4% | 33.1% | 0.79% / 2.3% | 0.3% / 2.1% |
| 50→200 m, drift σ 0.5° | **stereo** | 36.0% | 33.1% | **0% / 0.07%** | 3.4% / 10.1% |

Divergence and vertical error are unchanged; the mask doesn't affect them.

So the stereo mask removes nearly all unmasked uncomfortable parallax, which was the
main remaining comfort problem at 200 m. It costs about 3.5% of the frame (median) in
extra dimming. That's mostly the deliberate safety band: near the horizon ground
disparity changes slowly, so a 0.15° margin spans several rows.

## Bugs found while building it

- **False near matches at the top of the frame.** The aligned right image has an empty
  strip where the warp shifts it down, and the smooth sky above passed a variance test.
  SGBM snapped to its maximum disparity there, and column closure masked whole columns
  (26% wasted). Fixed with a horizontal-detail test and warp coverage.
- **Isolated false matches spread down their columns.** Fixed by requiring a 9-row run.
- **Skyline occlusions read as near.** Fixed by the "nothing near above far" check.
- **The SGBM right border read as near.** Fixed by excluding both borders from that rule.

## Limits and next steps

- **Too-near views should drop to 2D or shorten the baseline.** When most of the frame
  needs masking (the mountain wall above), the mask is right but stereo is pointless.
  This is a natural input to R4 (a baseline cap from the view): `needed_frac` comes for
  free from the mask.
- **Live viewer still uses the flat-ground mask.** It draws the mask in a WebGL shader;
  the stereo mask needs a readback and matching in the loop.
- **Rendered terrain is easy to match.** Real video adds noise, motion blur, exposure
  differences between the cameras, water and moving things (trees, waves). Re-check
  on Phase 2 footage, especially the "textured but unmatched = near" rule.
- **Heightfield assumption.** Downward closure assumes nothing overhangs. Wires, branches
  or an overhang above the cameras' line of sight would break it. That's unlikely at
  100 m altitude.

## Reproduce

```bash
# Any rendered flight (stereo mask is the default)
python -m hyperstereo.runner scenarios/b200.json --rtk --render --fps 1
# Same flight, old mask, for comparison
python -m hyperstereo.runner scenarios/b200.json --rtk --render --fps 1 --mask flat \
    --replay out/b200/flight.pkl --out out_flat
# Single scenes
python -m hyperstereo.sweep --mask stereo
```
