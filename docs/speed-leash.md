# Speed leash: don't outrun the drones

The pilot flies a virtual vehicle, the formation centre, at up to 6 m/s, and each drone
chases its slot beside it. Nothing stopped the centre from moving faster than the drones
can fly. On ArduCopter SITL, flying 6 m/s into a 6 m/s wind needs about 12 m/s through the
air, and the copter tops out near 10.6 m/s. It made 4.6 m/s over the ground and fell 559 m
behind its slot. The live narrowing then lagged the commanded baseline by up to 48 m,
because the drones had no speed left to slide sideways. The built-in sim has no airspeed
limit, so only SITL showed this.

## Rule (`FormationController._leash`, on by default, `--no-speed-leash`)

No wind estimate: it uses how far the drones trail their slots, which the controller
already knows. It catches anything that slows them (wind, a weak battery, a sluggish
autopilot).

1. **Leash.** Lag is the worst drone's distance behind its slot along the direction of
   travel. Past 25 m (`speed_leash_soft_m`) the pilot's horizontal speed is scaled down,
   to zero at 40 m (`speed_leash_hard_m`). SITL trails a steady ~15 m at 6 m/s in calm air,
   and the built-in sim ~8 m, so normal flight never triggers it.
2. **Top speed.** More than 25 m behind, the drones' position controllers ask for far more
   speed than they can fly. So once their along-track speed has levelled off there, that
   speed is their top speed in this direction. Both speed and levelling off are smoothed
   over 10 s, because gusts (σ 1.5 m/s, τ 4 s) swing the speed of a drone near its limit by
   about that much. The formation is then capped at 85% of the top speed (`speed_headroom`).
   Until the speed levels off, the leash alone holds them.
3. **Baseline changes.** A live narrowing or widening moves the drones sideways, which needs
   spare speed most of all. When one starts, the cap is brought back to 85% of the measured
   top speed and held until the change ends.
4. **Relaxing.** Otherwise the cap creeps back up at 0.01 m/s² (`speed_relax_mps2`), so when
   the wind drops, speed returns within a few minutes. If they fall 25 m behind again, the
   top speed is measured afresh, and replaces the old one whether higher or lower.
5. **Direction.** The cap holds only for the direction it was measured in. A turn of more
   than 45° drops it, so flying back downwind is at full speed.

The top speed is only ever measured while the drones are demonstrably at their limit. An
earlier version also re-capped whenever they fell slightly behind the formation's speed, and
it re-pinned at their current speed. With gusts both fired while the drones were merely
flying at the cap, and the cap ratcheted down to 2 m/s.

The HUD shows `SPEED n% (lag m)` while limited, and the event log notes when it starts
and clears. Telemetry has `speed_frac` and `lag`; the summary has `lag_max_m` and
`speed_limited_s`.

## Built-in sim airspeed limit

The sim's drones used to have linear drag (0.25/s) against 4 m/s² of thrust, which allowed
16 m/s through the air at any speed, so headwinds never slowed them. Drag is now quadratic,
sized so full thrust holds `max_airspeed_mps`:

- **15 m/s** by default, typical of camera drones. The default 6 m/s wind plus gusts never
  saturates them at the scenarios' 6 m/s.
- **10.5 m/s** (`--max-airspeed 10.5`) matches ArduCopter SITL's default quad.

The velocity loop also got anti-windup (as in ArduPilot): its integrator may only unwind
while thrust is saturated. Scenarios can set their own wind with `"wind_mps"` (from the west).
`wall.json` uses 3 m/s, so its 6 m/s approach is flyable on SITL; `--wind` overrides it.

## Results

`scenarios/wall.json` with a 6 m/s wind (`--wind 6`): 6 m/s into the wind (heading 288°, the
wind blows toward east), then back, then in again. Flight only, no rendering.

### ArduCopter SITL (3× speed-up)

| | No leash | Leash only | Leash + creeping cap | Leash + pinned cap | **Final (measured top speed)** |
|---|---|---|---|---|---|
| Worst lag behind slot | 559 m | 29 m | 25 m | 25 m | **29 m** |
| Ground speed into the wind | 4.6 m/s | 4.6 m/s | 4.5 m/s | 4.2 m/s | **4.4 m/s** |
| Ground speed downwind | | | 5.9 m/s | 5.9 m/s | **5.9 m/s** |
| Separation vs commanded baseline in stereo, worst | 48.5 m | 11.8 m | 3.6–10.2 m | 1.6 m | **1.7 m** (RMS 0.36 m) |
| Holds | 0 | 0 | 0 | 0 | **0** |

The columns are the versions in the order they were built. "Leash only" held the drones
flat out, with nothing spare for the live narrowing. "Creeping cap" varied between runs:
the cap spent part of each creep cycle above their limit, and the result depended on
whether the narrowing landed in one of those stretches. "Pinned cap" fixed that but
ratcheted down with gusts in the built-in sim (see Rule). The final version keeps the
separation within 1.7 m and gives up about 4% of the into-wind speed.

The into-wind drones now fall behind the scenario's timeline and stop short of the slope, so
the 2D fallback doesn't come into play.

### Built-in sim, `--max-airspeed 10.5` (SITL-like)

| | No leash | **Leash** |
|---|---|---|
| Worst lag behind slot | 566 m | **36 m** |
| Ground speed into the wind / downwind | 4.6 / 2.2 m/s (still catching up) | **3.7 / 5.9 m/s** |
| Separation vs commanded baseline in stereo, worst | 59.5 m (RMS 24.6 m) | **13.1 m** (RMS 2.1 m) |
| Holds | 0 | 0 |

Without the leash the sim now fails as SITL did (566 m behind, against SITL's 559 m). The
leash's worst separation error, 13 m, is at the start of the headwind leg (138 s). The
drones take longer to level off than on SITL (little thrust is left to accelerate near the
airspeed limit), and while the leash alone holds them at 25–35 m, a saturated drone drifts
downwind. After that the separation stays within a few metres.

With the default 15 m/s airspeed, no scenario engages the leash in the sim (worst lag 8 m).

## Reproduce

```bash
ARDUPILOT=~/ardupilot scripts/start_sitl.sh 3
python -m hyperstereo.runner scenarios/wall.json --sitl --rtk --wind 6
python -m hyperstereo.runner scenarios/wall.json --sitl --rtk --wind 6 --no-speed-leash --out out_noleash
# built-in sim, SITL-like airspeed
python -m hyperstereo.runner scenarios/wall.json --rtk --wind 6 --max-airspeed 10.5
python -m hyperstereo.runner scenarios/wall.json --rtk --wind 6 --max-airspeed 10.5 --no-speed-leash --out out_noleash
```
