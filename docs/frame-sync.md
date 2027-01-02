# Frame sync between the two video streams (R6)

The two drones' video streams arrive over separate links, so a left frame is paired with
a right frame captured at a slightly different time. Until now the sim assumed they were
simultaneous. It now models a skew: the right frame is rendered from the right camera's
pose `--frame-skew-ms` earlier (plus optional per-frame Gaussian jitter,
`--frame-jitter-ms`). The ground station doesn't know the skew and treats each pair as
simultaneous, so its telemetry, rectifier and drift tracker get no help.
(`SimConfig.frame_skew_s`, `frame_jitter_s`; `runner._pose_at` takes position from
interpolated history and attitude from the nearest step, so the white gimbal jitter keeps
its size.)

## What a skew can do

- **Attitude:** the two frames see different gimbal jitter and body motion. The
  feature rectifier measures the relative rotation from each pair itself, so this is
  corrected whatever the skew.
- **Position:** the right camera is v·τ from where the pair assumes, off the baseline.
  Moving along the view axis or vertically, that adds vertical disparity f·v·τ/Z, which
  depends on depth, so the rotation-only rectifier can't remove it. But the comfort mask
  already hides everything nearer than about 16·B, so the visible error is at most about
  f·v·τ/(16·B): 0.05° would need v·τ ≈ 2 m at B = 100 m (1 s of skew at 2 m/s).

## Results (built-in sim, RTK, rendered and scored)

Tour (mostly hovering in stereo):

| Skew | Stereo frames | Without lock | Vertical p95, median / worst | Worst divergence | Divergent frames |
|---|---|---|---|---|---|
| 0 ms | 665 | 0 | 0.037 / 0.146° | 0 | 0 |
| 40 ms | 665 | 0 | 0.038 / 0.113° | 0 | 0 |
| 100 ms | 672 | 0 | 0.038 / 0.127° | 0.008° | 0 |

`scenarios/climb.json`: stereo at B = 100 m while climbing at 2 m/s and flying 6 m/s
forward, then descending, cruising and hovering. Vertical p95 median per phase:

| Skew | Hover | Climb | Descend | Cruise | Divergent frames / no lock |
|---|---|---|---|---|---|
| 0 ms | 0.035° | 0.032° | 0.041° | 0.036° | 0 / 0 |
| 40 ms | 0.038° | 0.034° | 0.038° | 0.043° | 0 / 0 |
| 100 ms | 0.036° | 0.028° | 0.042° | 0.035° | 0 / 0 |
| 300 ms | 0.034° | 0.042° | 0.042° | 0.036° | 0 / 0 |
| 50 ms jitter (σ) | 0.034° | 0.033° | 0.041° | 0.042° | 0 / 0 |

Only 300 ms leaves a trace (climb phase, +0.01°). **Stream sync is not a tight
requirement: anything under about 100 ms is indistinguishable from perfect sync.** A
real ground station can simply pair the most recent frame from each stream. The tight
timing requirement is elsewhere: calibration sightings in motion (about 10 ms between a
strobe flash and the positions it's compared with; see docs/yaw-calibration.md).

Not modelled: rolling shutter, and frames that arrive too late to pair (dropped frames
would show as held frames in one eye).

## Reproduce

```bash
python -m hyperstereo.runner scenarios/climb.json --rtk --render --frame-skew-ms 100
```
