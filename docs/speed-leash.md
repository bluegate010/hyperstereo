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
   so normal flight never triggers it.
2. **Headroom.** The leash alone would balance with the drones flat out. So on engaging it
   also caps the speed at 85% (`speed_headroom`) of what the drones achieve along track
   (smoothed over 2 s).
3. **Relaxing.** The cap creeps back up at 0.01 m/s² (`speed_relax_mps2`), so when the wind
   drops, speed returns within a few minutes. If the drones fall 0.15 m/s behind the
   formation while near the cap, they're at their limit again: re-cap at once, rather than
   waiting for 25 m of lag.
4. **Baseline changes.** A live narrowing or widening moves the drones sideways, which needs
   spare speed most of all. When one starts, the cap is pinned once at 85% of the drones'
   current speed, then held until the change ends. Pinning every tick would ratchet it to
   zero, because the drones then fly at the cap.
5. **Direction.** The cap holds only for the direction it was measured in. A turn of more
   than 45° drops it, so flying back downwind is at full speed.

The HUD shows `SPEED n% (lag m)` while limited, and the event log notes when it starts
and clears. Telemetry has `speed_frac` and `lag`; the summary has `lag_max_m` and
`speed_limited_s`.

## Results

`scenarios/wall.json` on ArduCopter SITL (3× speed-up) with the default 6 m/s wind: 6 m/s
into the wind (heading 288°, the wind blows toward east), then back, then in again.
Flight only, no rendering.

| | No leash | Leash only | Leash + headroom | **Final (+ pinned during baseline changes)** |
|---|---|---|---|---|
| Worst lag behind slot | 559 m | 29 m | 25 m | **25 m** |
| Ground speed into the wind | 4.6 m/s | 4.6 m/s | 4.5 m/s | **4.2 m/s** |
| Ground speed downwind | | | 5.9 m/s | **5.9 m/s** |
| Separation vs commanded baseline in stereo, worst | 48.5 m | 11.8 m | 3.6–10.2 m | **1.6 m** (RMS 0.25 m) |
| Holds | 0 | 0 | 0 | **0** |

The headroom costs about 9% of the into-wind speed and buys a separation that follows the
baseline command. "Leash + headroom" varied between runs (3.6 m and 10.2 m): the cap spent
part of each creep cycle above the drones' limit, and the result depended on whether the
narrowing landed in one of those stretches. Pinning during baseline changes removed that.
The into-wind drones now trail behind the sim's timeline and stop short of the slope, so the
2D fallback doesn't come into play.

In the built-in sim the leash never engages (worst lag 5 m on the tour and 16.5 m on the wall
flight), so those results are unchanged.

## Limits

- **The thresholds suit SITL's position controller.** A real autopilot may trail its slot by
  more or less at speed; 25 m should be set from the normal trail seen in flight tests.
- **The built-in sim has no airspeed limit**, so it can't show the leash. Adding a max
  airspeed to its vehicle model would.
- **The speed the pilot asks for and the speed flown differ while limited.** The HUD says so,
  but a gamepad's stick position no longer maps to speed.
- **Vertical speed is not leashed** (±2 m/s, well within the copter's climb rate).

## Reproduce

```bash
ARDUPILOT=~/ardupilot scripts/start_sitl.sh 3
python -m hyperstereo.runner scenarios/wall.json --sitl --rtk
python -m hyperstereo.runner scenarios/wall.json --sitl --rtk --no-speed-leash --out out_noleash
```
