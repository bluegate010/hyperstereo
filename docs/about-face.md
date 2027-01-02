# About-face: 180° without flying

A 180° rotation flown as an arc sends each drone around a half circle of radius B/2: at
100 m that's 157 m each, about 26 s in the sim and 35 s on ArduCopter SITL in 6 m/s of wind
(the upwind drone is airspeed-limited). An about-face gets the same new view without
moving either drone.

## How it works

The drones sit on a line perpendicular to the view. If both turn to face the other way,
the one that was on the left of the old view is on the right of the new one, still a
baseline apart. So the two cameras make a valid stereo pair again once the eyes swap
drones.

1. The pilot presses **B** (keyboard) or **left stick click** (gamepad). In a scenario:
   `{"cmd": {"about_face": true}}`.
2. Stereo fades to 2D (0.6 s).
3. **ABOUT_FACE:** both drones hold position and yaw 180° in place, the gimbals with them:
   60°/s cruise, 120°/s² ramps (ArduCopter's default `ATC_SLEW_YAW` is 60°/s), about 3.4 s.
   The 2D feed shows the pan, as if the pilot turned their head. Stick input is ignored
   while turning, because the drones turn in place. Rotation and baseline requests are ignored too.
4. The formation heading becomes +180°. The eyes swap drones, along with everything kept
   per camera: yaw corrections and launch points (so recovery still lands each drone where
   it took off). The 2D feed stays on the same physical camera.
5. **Recalibration** (default): compass and gimbal yaw errors on real hardware usually
   depend on heading, so a correction measured facing north may not hold facing south. The
   drones haven't moved, so the strobe sightings start right away (2 s). The drift
   tracker, the live viewer's rectifier and its stereo-mask cap all start afresh: the scene
   is new. `about_face_recalibrate=False` keeps the old corrections, which is fine in the
   sim (its compass bias is constant); hardware needs a test before it's turned off.
6. Settle and fade in.

About-faces aren't used automatically for large rotations; Q/E/Z/C still fly the arc.

## Results

`scenarios/about_face.json` (B = 100 m in the scenario, about-face at 80 s and 150 s,
translation in between, then recovery):

| | Stereo gap per 180° |
|---|---|
| Flown 180° rotation, B 100 m, sim tour | 25.5 s |
| Flown 180° rotation, SITL tour (6 m/s wind) | 35.5 s |
| About-face, sim | 8.4 s |
| About-face, SITL | 8.4 s |

- On SITL the drones held position within 8 cm while yawing (err_l/err_r in telemetry).
- Rendered and scored (sim, 463 stereo frames): all with lock, 0 divergent frames,
  vertical p95 median 0.037°, worst 0.110°. The first frames after each swap are
  normal stereo, not inverted (pseudoscopic).
- After one about-face and recovery, each drone landed within 10 cm of its own launch point.
- Live viewer (headless Chromium, `--fast-start --rtk`): stereo back 8.4 s after B, right
  eye rectified with lock. The stereo mask was live again only where the headless
  round trip allowed it. Facing south, readback plus matching took 1.2 s against the
  1.5 s age limit, so the flat fallback showed. That happens without an about-face too
  (starting at heading 180), so it's the known slow-browser caveat, not this feature.

Where the time goes: 0.6 s fade out, 3.4 s turn, 2.0 s calibration, 1.8 s settling, 0.6 s
fade in. Without recalibration it's about 6.4 s.

## Things to check on hardware

- Props and landing gear are never in view, because the whole drone turns. A gimbal-only
  pan would need 180° of gimbal travel and would look back past the body.
- Yaw in place costs little power, but some frames yaw more slowly than 60°/s; set
  `about_face_rate_dps` from the airframe.
- Whether heading-dependent compass error is large enough to require the recalibration
  (it costs 2 s).
- Anything indexed by "left/right drone" in ground-station code should go by eye.
  In this repo the controller works in eye order internally and converts at its edges
  (`Output.eyes` maps eyes to drones). Fault injection by letter and the J gimbal knock in
  the live viewer go by eye. Scenario faults and telemetry columns (`l_*`, `r_*`) are
  by physical drone.
