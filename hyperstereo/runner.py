"""Scenario runner.

Pass 1 flies the scenario: simulator + formation controller at 50 Hz, logging telemetry
and the true camera poses at each video frame time.
Pass 2 (optional, parallel) renders both eyes for each frame, runs the stereo
pipeline (feature rectification, convergence, ground mask), composes SBS video and
scores every frame against ground truth.

Convergence needs to know the yaw between the two cameras (--yaw-ref):
  track  calibration plus image-based drift tracking (default; no terrain data)
  calib  mutual-sighting calibration from the controller only
  dem    predict feature distances from a terrain elevation model
  none   image-only percentile cap (no yaw reference)

Pass 2 runs offline, so the controller's `stereo_ok` input in pass 1 comes from the
settle criteria alone. Pass 2 then checks that the rectifier actually had lock on
every frame the pilot saw in stereo, and reports any frames where it didn't.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import subprocess
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import numpy as np

from .config import Config
from .controller import FORMATION_MODES, FormationController, Mode, PilotInput

ONE_SHOT = {"rotate_deg", "baseline_m", "view_pitch_deg", "start", "recover", "resume", "about_face"}


# ---------------------------------------------------------------------- scenario
@dataclass
class Scenario:
    name: str
    heading_deg: float
    baseline_m: float
    duration_s: float
    events: list[dict]
    wind_mps: float | None = None   # mean wind from the west; None = SimConfig default (6 m/s)

    @classmethod
    def load(cls, path: str | Path) -> "Scenario":
        d = json.loads(Path(path).read_text())
        return cls(d.get("name", Path(path).stem), d.get("heading_deg", 0.0), d.get("baseline_m", 50.0),
                   d.get("duration_s", 300.0), sorted(d["events"], key=lambda e: e["t"]), d.get("wind_mps"))


class Timeline:
    """Turns timed events into per-tick PilotInput. Velocities are sticky; others fire once."""

    def __init__(self, events: list[dict]):
        self.events = list(events)
        self.i = 0
        self.sticky = {"v_forward": 0.0, "v_right": 0.0, "v_up": 0.0}

    def step(self, t: float) -> tuple[PilotInput, list[dict]]:
        once: dict = {}
        faults: list[dict] = []
        while self.i < len(self.events) and self.events[self.i]["t"] <= t:
            e = self.events[self.i]
            self.i += 1
            for k, v in e.get("cmd", {}).items():
                if k in ONE_SHOT:
                    once[k] = v
                else:
                    self.sticky[k] = v
            if "fault" in e:
                faults.append(e["fault"])
        return PilotInput(**self.sticky, **once), faults


# ---------------------------------------------------------------------- pass 1: flight
VIEW_CAP_PERIOD_S = 1.0
_TERRAIN = None


def _terrain():
    global _TERRAIN
    if _TERRAIN is None:
        from .terrain import Terrain
        _TERRAIN = Terrain.generate()
    return _TERRAIN


# ArduCopter SITL's position estimate lags SIMSTATE truth by ~30 ms (fit over a tour; docs/maneuvers.md).
SITL_POS_LAG_S = 0.03


def _view_epoch(fr):
    """Frames with the same calibration and facing (about-faces swap the eyes)."""
    return fr["cal_count"], fr.get("face_count", 0)


def _pose_at(hist, t):
    """Camera pose at time t, interpolated from (time, CameraPose) history (clamped to it)."""
    from .sim import CameraPose
    ts = [h[0] for h in hist]
    if t <= ts[0]:
        return hist[0][1]
    if t >= ts[-1]:
        return hist[-1][1]
    i = int(np.searchsorted(ts, t))
    (t0, a), (t1, b) = hist[i - 1], hist[i]
    f = (t - t0) / (t1 - t0)
    # Position interpolated; attitude from the nearest step, since the gimbal jitter is white
    # per step and interpolating it would shrink it.
    n = a if f < 0.5 else b
    return CameraPose(a.pos + f * (b.pos - a.pos), n.yaw_deg, n.pitch_deg, n.roll_deg)


def fly(scn: Scenario, cfg: Config, frame_fps: float, backend=None):
    from .camera import cam_rotation
    from .sim import SimBackend
    from .viewcap import ViewSensor, baseline_cap
    backend = backend or SimBackend(cfg.sim)
    sensor = None
    if cfg.controller.view_cap:
        sensor = ViewSensor(_terrain(), cfg.camera.hfov_deg, cfg.camera.width, cfg.camera.height)
    next_cap = 0.0
    cap_meas = float("nan")
    ctrl = FormationController(cfg.controller, *backend.launch_positions,
                               heading_deg=scn.heading_deg, baseline_m=scn.baseline_m)
    tl = Timeline(scn.events)
    dt = cfg.sim.dt
    rows, frames, events = [], [], []
    next_frame = 0.0
    landed_at = None
    # Recent camera poses, so the right frame can be taken from earlier (frame skew, R6).
    skew, jitter = cfg.sim.frame_skew_s, cfg.sim.frame_jitter_s
    pose_hist: deque = deque(maxlen=max(2, int((abs(skew) + 4 * jitter) / dt) + 3))
    skew_rng = np.random.default_rng(cfg.sim.seed + 4242)
    t = 0.0
    while t < scn.duration_s:
        pilot, faults = tl.step(t)
        if pilot.start and ctrl.mode == Mode.IDLE:
            backend.launch()
        for fl in faults:
            backend.vehicles["LR".index(fl["vehicle"])].healthy = fl.get("healthy", False)
        states = backend.states()
        if sensor is not None and t >= next_cap and ctrl.mode in ctrl.CAP_MODES:
            # What the stereo matcher would measure: disparities of the current (rectified)
            # view at the current RTK baseline, turned into a cap.
            next_cap = t + VIEW_CAP_PERIOD_S
            cp = backend.camera_poses()
            c0, c1 = cp[ctrl.eyes[0]], cp[ctrl.eyes[1]]     # left eye, right eye
            b_est = float(np.linalg.norm(states[0].pos - states[1].pos))
            disp = sensor.disparities(c0.pos, cam_rotation(c0.yaw_deg, c0.pitch_deg, c0.roll_deg), c1.pos)
            cap_meas = baseline_cap(disp, b_est, cfg.camera.width, cfg.comfort, cfg.controller.view_cap_masked_frac)
            near_meas = baseline_cap(disp, b_est, cfg.camera.width, cfg.comfort, cfg.controller.near_2d_masked_frac)
            ctrl.set_view_cap(cap_meas, near_meas)
        out = ctrl.update(t, dt, pilot, states)
        events += out.events
        backend.step(dt, out.left, out.right)
        pl, pr = backend.true_positions()
        cams = backend.camera_poses()
        el, er = out.eyes                                   # drone feeding each eye
        pose_hist.append((t, cams[er]))
        f = out.formation
        rows.append({
            "t": round(t, 3), "mode": out.mode.value, "alpha": round(out.stereo_alpha, 3),
            "heading": round(f.heading_deg, 2), "baseline_cmd": round(f.baseline_m, 2),
            "sep_true": round(float(np.linalg.norm(pl - pr)), 3),
            "sep_h_true": round(float(np.linalg.norm((pl - pr)[:2])), 3),
            "dz_true": round(float(pl[2] - pr[2]), 3),
            "err_l": round(float(np.linalg.norm(states[0].pos - out.left.pos)), 3),
            "err_r": round(float(np.linalg.norm(states[1].pos - out.right.pos)), 3),
            **{f"{n}_{a}": round(float(v), 3) for n, p in (("l", pl), ("r", pr)) for a, v in zip("xyz", p)},
            # Autopilot estimates (position, velocity), e.g. to measure estimate lag against truth.
            **{f"e{n}_{a}": round(float(v), 3) for n, st in (("l", states[0]), ("r", states[1]))
               for a, v in zip("xyz", st.pos)},
            **{f"v{n}_{a}": round(float(v), 3) for n, st in (("l", states[0]), ("r", states[1]))
               for a, v in zip("xyz", st.vel)},
            "cam_dyaw": round(float(((cams[er].yaw_deg - cams[el].yaw_deg + 180) % 360) - 180), 3),
            "cam_dpitch": round(cams[er].pitch_deg - cams[el].pitch_deg, 3),
            "cam_droll": round(cams[er].roll_deg - cams[el].roll_deg, 3),
            "yaw_cal": int(out.yaw_calibrated),
            "baseline_goal": round(out.baseline_goal_m, 2),
            "view_cap": round(out.view_cap_m, 2) if np.isfinite(out.view_cap_m) else "",
            "view_cap_meas": round(cap_meas, 1) if np.isfinite(cap_meas) else "",
            "near_cap": round(out.near_cap_m, 1) if np.isfinite(out.near_cap_m) else "",
            "speed_frac": round(out.speed_frac, 3), "lag": round(out.lag_m, 2),
        })
        if frame_fps > 0 and t >= next_frame and out.mode in (FORMATION_MODES | {Mode.HOLD}):
            next_frame = t + 1.0 / frame_fps
            frames.append({
                "t": t, "mode": out.mode.value, "alpha": out.stereo_alpha, "mono": out.mono_source,
                "baseline_est": float(np.linalg.norm(states[0].pos - states[1].pos)),
                "agl_est": float((states[0].pos[2] + states[1].pos[2]) / 2),
                "heading": f.heading_deg,
                "poses": [asdict(cams[el]), asdict(_pose_at(pose_hist, t - skew - (
                    skew_rng.normal(0.0, jitter) if jitter > 0 else 0.0)))],
                "est": [{"pos": s.pos.tolist(), "yaw": (s.cam_yaw_deg + c) % 360.0, "pitch": s.cam_pitch_deg,
                         "roll": s.cam_roll_deg}
                        for s, c in ((states[i], out.yaw_corr_deg[i]) for i in (el, er))],
                "yaw_cal": out.yaw_calibrated, "cal_count": out.cal_count, "face_count": out.face_count,
            })
        if out.land_now:
            backend.land()
        if out.mode == Mode.LANDED:
            landed_at = landed_at if landed_at is not None else t
            if t - landed_at > 1.0:
                break
        t += dt
    backend.close()
    return rows, frames, events


def summarize_flight(rows: list[dict], events: list[str], cfg: Config) -> dict:
    t = np.array([r["t"] for r in rows])
    mode = np.array([r["mode"] for r in rows])
    stereo = mode == Mode.STEREO.value
    dt = cfg.sim.dt
    s = {
        "duration_s": float(t[-1]) if len(t) else 0.0,
        "final_mode": mode[-1] if len(mode) else None,
        "time_in_stereo_s": float(stereo.sum() * dt),
        "min_separation_m": float(min(r["sep_true"] for r in rows)),
        "min_separation_airborne_m": float(min((r["sep_true"] for r in rows
                                                 if min(r["l_z"], r["r_z"]) > 2.0), default=np.nan)),
        "holds": sum("-> HOLD" in e for e in events),
        "lag_max_m": float(max((r["lag"] for r in rows), default=0.0)),
        "speed_limited_s": float(sum(r["speed_frac"] < 0.99 for r in rows) * dt),
    }
    if stereo.any():
        bcmd = np.array([r["baseline_cmd"] for r in rows])[stereo]
        sep = np.array([r["sep_h_true"] for r in rows])[stereo]
        dz = np.array([r["dz_true"] for r in rows])[stereo]
        s["stereo_baseline_err_rms_m"] = float(np.sqrt(np.mean((sep - bcmd) ** 2)))
        s["stereo_baseline_err_max_m"] = float(np.max(np.abs(sep - bcmd)))
        s["stereo_dz_max_m"] = float(np.max(np.abs(dz)))
        for k in ("cam_dyaw", "cam_dpitch", "cam_droll"):
            s[f"stereo_{k}_p95_deg"] = float(np.percentile(np.abs([r[k] for r in np.array(rows)[stereo]]), 95))
        # True yaw between the cameras, median per stereo segment: the static part that
        # convergence has to get right (frame-to-frame jitter averages out).
        seg, segs = [], []
        for r, st in zip(rows, stereo):
            if st:
                seg.append(r["cam_dyaw"])
            elif seg:
                segs.append(seg); seg = []
        if seg:
            segs.append(seg)
        s["stereo_cam_dyaw_segment_median_deg"] = [round(float(np.median(x)), 3) for x in segs]
    # Time from each maneuver start (STEREO -> FADING_OUT) back to STEREO.
    outs, gaps = None, []
    for r in rows:
        if r["mode"] == Mode.FADING_OUT.value and outs is None:
            outs = r["t"]
        if r["mode"] == Mode.STEREO.value and outs is not None:
            gaps.append(round(r["t"] - outs, 2))
            outs = None
    s["stereo_gaps_s"] = gaps
    return s


# ---------------------------------------------------------------------- pass 2: render
_W: dict = {}


def _worker_init(cfg_dict, yaw_ref="track", track_ref_s=2.0, mask="stereo", track_rebase=0.1):
    from .camera import intrinsics
    from .stereo import FeatureRectifier, make_dem_depth_fn
    from .terrain import Terrain
    cfg = Config(**{k: v for k, v in cfg_dict.items()})
    _W["cfg"] = cfg
    _W["yaw_ref"] = yaw_ref
    _W["mask"] = mask
    _W["T"] = Terrain.generate()
    _W["K"] = intrinsics(cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg)
    _W["dem"] = make_dem_depth_fn(_W["T"]) if yaw_ref == "dem" else None
    _W["rect"] = FeatureRectifier(_W["K"])
    from .drift import DriftTracker
    _W["track"] = DriftTracker(_W["K"], ref_window_s=track_ref_s, rebase_frac=track_rebase)


def _render_chunk(args):
    import cv2

    from .camera import cam_rotation
    from .stereo import auto_convergence, calib_margin_px, comfort_metrics, compose_sbs, ground_mask, stereo_mask
    chunk, outdir = args
    cfg, T, K, dem, rect = _W["cfg"], _W["T"], _W["K"], _W["dem"], _W["rect"]
    W, H = cfg.camera.width, cfg.camera.height
    rect.reset()
    tracker = _W["track"]
    tracker.reset()
    cal_id = None
    results = []
    for idx, fr in chunk:
        imgs, rngs, Rs, ps = [], [], [], []
        for p in fr["poses"]:
            R = cam_rotation(p["yaw_deg"], p["pitch_deg"], p["roll_deg"])
            img, rg = T.render(np.array(p["pos"]), R, K, W, H)
            imgs.append(img); rngs.append(rg); Rs.append(R); ps.append(np.array(p["pos"]))
        calibrated = _W["yaw_ref"] in ("calib", "track") and fr["yaw_cal"]
        known = 0.0 if calibrated else None  # gimbals already corrected
        if _view_epoch(fr) != cal_id:   # new calibration or about-face: rebuild the drift tracker's cloud
            cal_id = _view_epoch(fr)
            tracker.reset()
        if fr["alpha"] == 0.0:
            rect.reset()  # don't smooth stereo estimates with 2D frames (gimbals may be panned or slewing)
        use_track = calibrated and _W["yaw_ref"] == "track" and fr["alpha"] > 0.0
        res = rect.estimate(imgs[0], imgs[1], yaw_deg=tracker.yaw_deg if use_track else known)
        el, er = fr["est"]
        Rl_est = cam_rotation(el["yaw"], el["pitch"], el["roll"])
        if use_track:
            conv = tracker.step(res, Rl_est, np.array(el["pos"]), fr["baseline_est"], fr["t"])
        else:
            conv = auto_convergence(res, K, Rl_est, np.array(el["pos"]), fr["baseline_est"], dem,
                                    known_rel_yaw_deg=known,
                                    inf_margin_px=calib_margin_px(K) if known is not None else 1.0)
        ml = ground_mask(K, W, H, el["yaw"], el["pitch"], el["roll"], fr["agl_est"], fr["baseline_est"], cfg.comfort)
        mr = ground_mask(K, W, H, er["yaw"], er["pitch"], er["roll"], fr["agl_est"], fr["baseline_est"], cfg.comfort)
        mstats = {}
        if _W["mask"] == "stereo" and fr["alpha"] > 0.0:
            ml, mr, mstats = stereo_mask(imgs[0], imgs[1], conv.H, conv.shift_px, K, cfg.comfort, ml, rect=res)
        cm = comfort_metrics(K, W, H, ((ps[0], Rs[0]), (ps[1], Rs[1])), rngs, conv.H, conv.shift_px, ml, cfg.comfort)
        sbs = compose_sbs(imgs[0], imgs[1], conv.H, conv.shift_px, ml, mr, fr["alpha"], fr["mono"])
        frame = (np.clip(sbs, 0, 1)[..., ::-1] * 255).astype(np.uint8).copy()
        _hud(frame, W, fr, res, conv)
        cv2.imwrite(str(Path(outdir) / f"f{idx:05d}.png"), frame)
        results.append({"idx": idx, "t": round(fr["t"], 2), "mode": fr["mode"], "alpha": round(fr["alpha"], 3),
                        "lock": bool(res.ok), "inliers": res.inliers, "resid_px": round(res.resid_vert_px, 3),
                        "conv_method": conv.method, "yaw_corr_deg": round(conv.yaw_corr_deg, 3),
                        "mask_valid_frac": round(mstats.get("valid_frac", float("nan")), 3),
                        **cm.as_dict()})
    return results


def _hud(frame, W, fr, res, conv):
    """Draw the HUD in both eyes with a small crossed disparity so it floats in front."""
    import cv2
    lines = [f"{fr['mode']}  B={fr['baseline_est']:.0f}m  hdg={fr['heading']:.0f}",
             f"lock={'Y' if res.ok else 'N'} ({res.inliers})  stereo={fr['alpha']:.2f}"]
    for eye, dx in ((0, 6), (1, -6)):
        for i, s in enumerate(lines):
            org = (eye * W + 8 + dx, 16 + 15 * i)
            cv2.putText(frame, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(frame, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)


def render_frames(frames, cfg: Config, outdir: Path, workers: int, yaw_ref: str = "track",
                  track_ref_s: float = 2.0, mask: str = "stereo", track_rebase: float = 0.1) -> list[dict]:
    outdir.mkdir(parents=True, exist_ok=True)
    items = list(enumerate(frames))
    n = max(1, workers)
    # Keep each calibration's frames in one chunk: the drift tracker (and rectifier smoothing)
    # carry state from frame to frame, built from the first stereo frame after calibration.
    groups: list[list] = []
    for it in items:
        if not groups or _view_epoch(groups[-1][-1][1]) != _view_epoch(it[1]):
            groups.append([])
        groups[-1].append(it)
    groups.sort(key=len, reverse=True)
    bins: list[list] = [[] for _ in range(min(n, len(groups)))]
    for g in groups:  # largest first into the emptiest bin
        min(bins, key=len).extend(g)
    chunks = [(sorted(b, key=lambda x: x[0]), str(outdir)) for b in bins if b]
    cfg_dict = {f.name: getattr(cfg, f.name) for f in fields(cfg)}
    with ProcessPoolExecutor(n, initializer=_worker_init, initargs=(cfg_dict, yaw_ref, track_ref_s, mask, track_rebase)) as ex:
        out = [r for chunk in ex.map(_render_chunk, chunks) for r in chunk]
    return sorted(out, key=lambda r: r["idx"])


def summarize_frames(fm: list[dict]) -> dict:
    shown = [r for r in fm if r["alpha"] > 0]
    full = [r for r in fm if r["alpha"] >= 1.0]
    s = {"frames": len(fm), "stereo_frames": len(full),
         "stereo_frames_without_lock": sum(not r["lock"] for r in shown)}
    if full:
        for k in ("vert_p95_deg", "max_divergence_deg", "crossed_p99_deg", "violation_frac", "masked_frac",
                  "needed_frac", "missed_frac", "overmask_frac"):
            v = np.array([r[k] for r in full])
            s[f"{k}_median"] = round(float(np.median(v)), 4)
            s[f"{k}_worst"] = round(float(v.max()), 4)
        s["divergent_frames"] = sum(r["max_divergence_deg"] > 0.1 for r in full)
        s["conv_methods"] = {m: sum(r["conv_method"] == m for r in full) for m in sorted({r["conv_method"] for r in full})}
    return s


def encode(outdir: Path, fps: float, mp4: Path) -> bool:
    if not shutil.which("ffmpeg"):
        return False
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", str(outdir / "f%05d.png"),
           "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(mp4)]
    return subprocess.run(cmd).returncode == 0


# ---------------------------------------------------------------------- CLI
def main(argv=None):
    ap = argparse.ArgumentParser(description="Run a hyperstereo formation scenario in simulation.")
    ap.add_argument("scenario")
    ap.add_argument("--out", default="out")
    ap.add_argument("--render", action="store_true", help="render SBS video and score stereo comfort")
    ap.add_argument("--fps", type=float, default=4.0)
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--height", type=int, default=270)
    ap.add_argument("--hfov", type=float, default=60.0)
    ap.add_argument("--workers", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--rtk", action="store_true", help="RTK-grade GPS (2 cm) instead of ~1 m")
    ap.add_argument("--wind", type=float, default=None, help="mean wind speed m/s (from the west)")
    ap.add_argument("--baseline-max", type=float, default=None, help="override the maximum baseline, m")
    ap.add_argument("--yaw-ref", choices=("track", "calib", "dem", "none"), default="track",
                    help="how convergence learns the yaw between the cameras (see module docstring)")
    ap.add_argument("--no-calib", action="store_true", help="skip the in-flight yaw calibration step")
    ap.add_argument("--mask", choices=("stereo", "flat"), default="stereo",
                    help="stereo: mask from the pair's own disparity; flat: flat ground at height above launch")
    ap.add_argument("--track-rebase", type=float, default=0.1,
                    help="re-anchor the drift tracker on the calibration when the baseline has changed "
                         "by this fraction since its reference (0 = never)")
    ap.add_argument("--track-ref", type=float, default=2.0,
                    help="drift tracker: seconds after calibration used to build the reference cloud")
    ap.add_argument("--compass-drift", type=float, default=None,
                    help="heading-reference drift sigma, deg (default from SimConfig)")
    ap.add_argument("--replay", default=None,
                    help="skip the flight: re-render a flight saved by an earlier --render run "
                         "(<out>/<scenario>/flight.pkl), e.g. to compare --yaw-ref on one SITL flight")
    ap.add_argument("--sitl", action="store_true", help="fly two ArduPilot SITL instances instead of the built-in sim")
    ap.add_argument("--no-view-cap", action="store_true", help="don't cap the baseline from the view (R4)")
    ap.add_argument("--no-near-2d", action="store_true",
                    help="stay in stereo even when the view is too near at the minimum baseline")
    ap.add_argument("--no-speed-leash", action="store_true",
                    help="don't slow the formation when the drones fall behind their slots")
    ap.add_argument("--max-airspeed", type=float, default=None,
                    help="built-in sim: drones' top airspeed, m/s (default 15; SITL's quad ~10.5)")
    ap.add_argument("--transit-profile", action="store_true",
                    help="R8 option: ramp rotations and baseline changes within --transit-accel")
    ap.add_argument("--velocity-ff", action="store_true",
                    help="R8 option: send slot velocity as feed-forward with each position setpoint")
    ap.add_argument("--transit-speed", type=float, default=None, help="max drone speed on a rotation arc, m/s")
    ap.add_argument("--transit-accel", type=float, default=None, help="R8: tangential acceleration limit, m/s^2")
    ap.add_argument("--transit-centripetal", type=float, default=None, help="R8: centripetal acceleration limit, m/s^2")
    ap.add_argument("--no-calib-move", action="store_true",
                    help="take calibration sightings only once the drones are nearly still")
    ap.add_argument("--calib-lag-ms", type=float, default=None,
                    help="position-estimate lag to compensate in moving sightings (default 0 sim, 30 SITL)")
    ap.add_argument("--frame-skew-ms", type=float, default=0.0,
                    help="R6: right video frame captured this much earlier than its left partner")
    ap.add_argument("--frame-jitter-ms", type=float, default=0.0,
                    help="R6: per-frame random skew (standard deviation), ms")
    ap.add_argument("--view-cap-frac", type=float, default=None,
                    help="view cap: max fraction of the frame beyond the comfort limit (default 0.6)")

    a = ap.parse_args(argv)

    cfg = Config()
    cfg.sim.seed = a.seed
    cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg = a.width, a.height, a.hfov
    if a.rtk:
        cfg.sim.gps_sigma_m = 0.02
    if a.baseline_max is not None:
        cfg.controller.baseline_max_m = a.baseline_max
    if a.wind is not None:
        cfg.sim.wind_mean = (0.0, a.wind, 0.0)
    if a.no_calib:
        cfg.controller.calibrate = False
    if a.no_view_cap:
        cfg.controller.view_cap = False
    if a.no_near_2d:
        cfg.controller.near_2d = False
    if a.no_speed_leash:
        cfg.controller.speed_leash = False
    if a.max_airspeed is not None:
        cfg.sim.max_airspeed_mps = a.max_airspeed
    if a.view_cap_frac is not None:
        cfg.controller.view_cap_masked_frac = a.view_cap_frac
    if a.transit_profile:
        cfg.controller.transit_profile = True
    if a.velocity_ff:
        cfg.controller.velocity_ff = True
    if a.transit_speed is not None:
        cfg.controller.transit_speed_mps = a.transit_speed
    if a.transit_accel is not None:
        cfg.controller.transit_accel_mps2 = a.transit_accel
    if a.transit_centripetal is not None:
        cfg.controller.transit_centripetal_mps2 = a.transit_centripetal
    if a.no_calib_move:
        cfg.controller.calib_on_move = False
    if a.calib_lag_ms is not None:
        cfg.controller.calib_lag_s = a.calib_lag_ms / 1000.0
    elif a.sitl:
        cfg.controller.calib_lag_s = SITL_POS_LAG_S
    cfg.sim.frame_skew_s = a.frame_skew_ms / 1000.0
    cfg.sim.frame_jitter_s = a.frame_jitter_ms / 1000.0
    if a.compass_drift is not None:
        cfg.sim.compass_drift_sigma_deg = a.compass_drift
    if cfg.controller.calibrate and not a.rtk:
        print("warning: yaw calibration needs RTK; with ~1 m GPS the bearing between the drones is "
              "only known to ~2 deg at B = 50 m. Pass --rtk.")
    scn = Scenario.load(a.scenario)
    if scn.wind_mps is not None and a.wind is None:
        cfg.sim.wind_mean = (0.0, scn.wind_mps, 0.0)
    out = Path(a.out) / scn.name
    out.mkdir(parents=True, exist_ok=True)

    import pickle
    if a.replay:
        with open(a.replay, "rb") as fh:
            rows, frames, events = pickle.load(fh)
    else:
        backend = None
        if a.sitl:
            from .sitl import SitlBackend
            backend = SitlBackend(cfg.sim)
        rows, frames, events = fly(scn, cfg, a.fps if a.render else 0.0, backend)
        if a.render:
            with open(out / "flight.pkl", "wb") as fh:
                pickle.dump((rows, frames, events), fh)
    with open(out / "telemetry.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / "events.log").write_text("\n".join(events) + "\n")
    summary = {"scenario": scn.name, "yaw_ref": a.yaw_ref, "mask": a.mask, "calibrate": cfg.controller.calibrate,
               "rtk": a.rtk, "flight": summarize_flight(rows, events, cfg)}
    print("\n".join(events))

    if a.render and frames:
        fdir = out / "frames"
        if fdir.exists():
            shutil.rmtree(fdir)
        fm = render_frames(frames, cfg, fdir, a.workers, a.yaw_ref, a.track_ref, a.mask, a.track_rebase)
        with open(out / "frames.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(fm[0]))
            w.writeheader()
            w.writerows(fm)
        summary["stereo"] = summarize_frames(fm)
        if encode(fdir, a.fps, out / "sbs.mp4"):
            summary["video"] = str(out / "sbs.mp4")
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    main()
