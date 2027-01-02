"""Real-time viewer server: fly the formation live with a joystick in an SBS headset.

    python -m hyperstereo.live            # built-in sim
    python -m hyperstereo.live --sitl     # two ArduPilot SITL instances (scripts/start_sitl.sh 1)

Then open http://localhost:8765 in a browser (Chrome/Edge/Firefox), go full screen
on the headset display, and plug in a gamepad.

Architecture: a thread runs the backend (sim or SITL) and the unchanged
FormationController at 50 Hz in real time. An aiohttp server serves the
three.js viewer and the terrain assets, and streams state snapshots over a
WebSocket. The browser renders both eyes on the GPU from the drones' *true*
camera poses and sends pilot input back.

Stereo correction runs in the browser as rotation-only rectification: the right eye
is rendered with the left camera's orientation, plus a small residual error
matching what the feature/DEM pipeline achieved offline (about 0.03 deg). Toggle it off
(T) to see the raw, misaligned pair.

Ground mask (M cycles stereo / flat / off). In stereo mode it's measured like the
offline pipeline and like a companion computer would: about 10 times a second the
browser renders a small copy of both eyes, reads the pixels back and sends them over the
WebSocket. The server runs `stereo_mask` (dense matching on the pair) and returns both
eye masks. The compositor applies them, re-projected by the camera rotation since
capture so the mask doesn't lag behind pitch changes. Whenever no recent mask is
available it falls back to the flat-ground mask (dims everything below the elevation
where flat ground at the current height would be too near). `--mask-check` also scores
every live mask against ground truth: GET /maskstats.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import struct
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

from .camera import cam_rotation, intrinsics, project
from .config import Config
from .controller import FormationController, Mode, PilotInput
from .stereo import FeatureRectifier, RectifyResult, ground_disparity, ground_mask_R, small_rotation, stereo_mask
from .viewcap import baseline_cap_masked
from .terrain import Terrain

VIEWER_DIR = Path(__file__).parent / "viewer"
MAX_SPEED = 6.0      # m/s, full stick
MAX_CLIMB = 2.0      # m/s
PITCH_RATE = 10.0    # deg/s, full trigger
ONE_SHOT = {"rotate_deg", "baseline_delta", "start", "recover", "resume", "about_face"}
MASK_MODES = ("stereo", "flat", "off")
MASK_CAP_MAX_AGE_S = 2.0   # use the browser masks' baseline cap while this fresh
RECT_MAX_AGE_S = 3.0       # rectify the right eye from the browser frames while this fresh
LOCK_GRACE_S = 0.5         # latest estimate failed and none with lock for this long: fade to 2D
LOCK_FADE_OUT_S, LOCK_FADE_IN_S = 0.5, 1.0
GIMBAL_KICK_DEG = 7.0      # J key (sim): knock the right gimbal to test lock loss
MAX_MASK_PIXELS = 960 * 540


def pack(header: dict, *arrays: np.ndarray) -> bytes:
    """Binary WebSocket message: uint32 header length, JSON header, then raw uint8 arrays."""
    h = json.dumps(header).encode()
    return struct.pack("<I", len(h)) + h + b"".join(a.astype(np.uint8).tobytes() for a in arrays)


def unpack(data: bytes) -> tuple[dict, memoryview]:
    n = struct.unpack_from("<I", data)[0]
    return json.loads(bytes(data[4:4 + n])), memoryview(data)[4 + n:]


class MaskWorker:
    """Runs the stereo ground mask on frames read back from the browser.

    Frames arrive as 8-bit gray, rows bottom-up (WebGL readback order), already rectified
    and converged by the renderer, so the displayed disparity is the image disparity
    (H = identity, shift 0). Masks go back in the same row order.
    """

    def __init__(self, session: "LiveSession", check: bool):
        self.session, self.check = session, check
        self.lock = threading.Lock()
        self.check_lock = threading.Lock()
        self.orb = cv2.ORB_create(nfeatures=400, fastThreshold=10)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.stats = {"frames": 0, "ms": [], "checked": 0, "missed": [], "over": [], "needed": [],
                      "masked": [], "missed_flat": [], "over_flat": [], "rect_frames": 0, "rect_ok": 0}
        self.rect: FeatureRectifier | None = None
        self.rect_key = None
        self.rect_last = -1e9
        self.rect_epoch_seen = -1

    def compute(self, data: bytes) -> tuple[bytes, dict | None]:
        hdr, body = unpack(data)
        w, h = int(hdr["w"]), int(hdr["h"])
        if not (16 <= w and 16 <= h and w * h <= MAX_MASK_PIXELS) or len(body) != 2 * w * h:
            raise ValueError("bad mask frame")
        t0 = time.perf_counter()
        gl = np.flipud(np.frombuffer(body[:w * h], np.uint8).reshape(h, w))
        gr = np.flipud(np.frombuffer(body[w * h:], np.uint8).reshape(h, w))
        K = intrinsics(w, h, float(hdr["hfov"]))
        RL = np.array(hdr["RL"], float).T
        RR = np.array(hdr["RR"], float).T
        with self.session.lock:
            agl, b = self.session.mask_ctx
        cfg = self.session.cfg
        raw = bool(hdr.get("raw"))
        with self.lock:
            if raw:
                # R7: the right frame is the raw camera view, as on hardware. Rectify it with the
                # real feature rectifier (yaw held at 0: the gimbals are yaw-calibrated), tell the
                # session the correction and whether it has lock, and mask in rectified coordinates.
                res = self._rectify(gl, gr, K, w, h, float(hdr["hfov"]))
                H = res.H
                S = small_rotation(*np.radians(res.angles_deg))
                RR = RR @ S.T                   # rectified right camera = what the mask assumes
                with self.session.lock:
                    self.session.on_rectify(res, S)
            else:
                res, H = self._features(gl, gr), np.eye(3)
            if not hdr.get("mask", True):
                ms = (time.perf_counter() - t0) * 1000
                return pack({"id": hdr["id"], "nomask": True, "ms": round(ms, 1), "lock": bool(res.ok),
                             "inliers": res.inliers}), None
            flat = ground_mask_R(K, w, h, RL, agl, b, cfg.comfort)
            ml, mr, st = stereo_mask(gl, gr, H, 0.0, K, cfg.comfort, flat, rect=res,
                                     ground_disp=ground_disparity(K, w, h, RL, agl, b))
        # Baseline cap from this mask (replaces the sim depth sensor while masks keep coming).
        b_cap = float(np.linalg.norm(np.subtract(hdr["posL"], hdr["posR"])))
        cc = cfg.controller
        caps = tuple(baseline_cap_masked(st["cap_disp"], b_cap, w, cfg.comfort, f, st["beyond_frac"])
                     for f in (cc.view_cap_masked_frac, cc.near_2d_masked_frac))
        with self.session.lock:
            self.session.mask_cap = (time.monotonic(), *caps)
        ms = (time.perf_counter() - t0) * 1000
        self.stats["frames"] += 1
        self.stats["ms"].append(ms)
        reply = pack({"id": hdr["id"], "w": w, "h": h, "ms": round(ms, 1),
                      "valid": round(st["valid_frac"], 3)},
                     np.flipud(np.clip(ml * 255, 0, 255)), np.flipud(np.clip(mr * 255, 0, 255)))
        job = (hdr, K, ml, flat, RR) if self.check else None
        return reply, job

    def _rectify(self, gl, gr, K, w, h, hfov) -> RectifyResult:
        key = (w, h, round(hfov, 3))
        now = time.monotonic()
        if self.rect is None or key != self.rect_key:
            self.rect, self.rect_key = FeatureRectifier(K, nfeatures=800), key
        elif now - self.rect_last > RECT_MAX_AGE_S or self.session.rect_epoch != self.rect_epoch_seen:
            self.rect.reset()           # frames stopped (2D, new flight) or eyes swapped: start afresh
        self.rect_last = now
        self.rect_epoch_seen = self.session.rect_epoch
        res = self.rect.estimate(gl, gr, yaw_deg=0.0)
        self.stats["rect_frames"] += 1
        self.stats["rect_ok"] += int(res.ok)
        return res

    def _features(self, gl, gr) -> RectifyResult:
        """Sparse matches to seed the mask where disparity is beyond the dense search range.
        The rendered pair is already rectified, so a match is kept if its rows agree."""
        kl, dl = self.orb.detectAndCompute(gl, None)
        kr, dr = self.orb.detectAndCompute(gr, None)
        pl = pr = np.zeros((0, 2))
        if dl is not None and dr is not None:
            m = self.matcher.match(dl, dr)
            if m:
                pl = np.array([kl[x.queryIdx].pt for x in m])
                pr = np.array([kr[x.trainIdx].pt for x in m])
                keep = (np.abs(pl[:, 1] - pr[:, 1]) < 1.0) & (pl[:, 0] - pr[:, 0] > -16)
                pl, pr = pl[keep], pr[keep]
        return RectifyResult(True, np.eye(3), np.zeros(3), len(pl), 0.0, pl, pr)

    def score(self, job):
        """Ground truth for one live mask: which pixels really exceed the comfort limit."""
        if not self.check_lock.acquire(blocking=False):
            return  # still scoring the previous frame
        try:
            hdr, K, ml, flat, RR = job
            h, w = ml.shape
            Ks = []
            for i in range(2):  # the renderer shifts each eye's image for convergence
                Ki = K.copy()
                Ki[0, 2] += float(hdr["shift_ndc"][i]) * w / 2
                Ks.append(Ki)
            RL = np.array(hdr["RL"], float).T
            pL, pR = np.array(hdr["posL"], float), np.array(hdr["posR"], float)
            step = 2
            _, rng = self.session.terrain.render(pL, RL, Ks[0], w, h)
            from .camera import pixel_grid, pixel_rays
            u, v = pixel_grid(w, h, step)
            d = pixel_rays(Ks[0], RL, u, v)
            r = rng[::step, ::step]
            fin = np.isfinite(r)
            P = pL + d * np.where(fin, r, 0.0)[..., None]
            ur, _, _ = project(P, pR, RR, Ks[1])
            ui, _, _ = project(d, pR, RR, Ks[1], at_infinity=True)
            dx = u - np.where(fin, ur, ui)
            cfg = self.session.cfg
            lim = cfg.comfort.max_crossed_disparity_deg / (cfg.comfort.display_hfov_deg / w)
            need = dx > lim
            for name, m in (("", ml), ("_flat", flat)):
                vis = m[::step, ::step] < 0.5
                self.stats["missed" + name].append(float((vis & need).mean()))
                self.stats["over" + name].append(float((~vis & ~need).mean()))
            self.stats["needed"].append(float(need.mean()))
            self.stats["masked"].append(float((ml[::step, ::step] >= 0.5).mean()))
            self.stats["checked"] += 1
        finally:
            self.check_lock.release()

    def summary(self) -> dict:
        s = self.stats
        def agg(x):
            return {"median": round(float(np.median(x)), 4), "worst": round(float(np.max(x)), 4)} if x else None
        out = {"frames": s["frames"], "ms": agg(s["ms"]), "checked": s["checked"],
               "rect_frames": s["rect_frames"], "rect_ok": s["rect_ok"]}
        for k in ("needed", "masked", "missed", "over", "missed_flat", "over_flat"):
            out[k] = agg(s[k])
        return out


class LiveSession:
    def __init__(self, cfg: Config, sitl: bool, heading: float, baseline: float, terrain: Terrain,
                 mask_mode: str = "stereo", fast_start: bool = False):
        self.cfg, self.sitl, self.heading, self.baseline, self.terrain = cfg, sitl, heading, baseline, terrain
        self.lock = threading.Lock()
        self.axes = {"fwd": 0.0, "right": 0.0, "up": 0.0, "pitch": 0.0}
        self.pending: list[dict] = []
        self.default_mask = mask_mode
        self.fast_start = fast_start and not sitl
        self.warp = False   # running faster than real time (fast start, until first stereo)
        self.flags = {"rectify": True, "mask": mask_mode}
        self.mask_ctx = (100.0, 50.0)   # (height above ground, baseline) for the flat-ground fallback
        self.events: deque[str] = deque(maxlen=8)
        self.snapshot: dict | None = None
        self.seq = 0
        self.stop = threading.Event()
        self.reset_req = False
        self.rng = np.random.default_rng(cfg.sim.seed + 100)
        self._new_flight()

    # ------------------------------------------------------------------ setup
    def _new_flight(self):
        if self.sitl:
            from .sitl import SitlBackend
            if getattr(self, "backend", None) is not None:
                self.backend.close()
            self.backend = SitlBackend(self.cfg.sim)
        else:
            from .sim import SimBackend
            self.cfg.sim.seed += 1
            self.backend = SimBackend(self.cfg.sim)
        self.ctrl = FormationController(self.cfg.controller, *self.backend.launch_positions,
                                        heading_deg=self.heading, baseline_m=self.baseline)
        self.rect_err = np.zeros(3)  # residual rectification error, deg (pitch, yaw, roll), without browser frames
        self.rect_S = np.eye(3)      # right-camera correction from the feature rectifier (R7)
        self.rect_t = -1e9           # wall time of the latest rectifier estimate
        self.lock_ok_t = -1e9        # ... and of the latest one with lock
        self.lock_info = (False, 0, float("inf"))   # ok, inliers, vertical residual px
        self.lock_alpha = 1.0        # stereo fades out while the rectifier has no lock
        self.lock_lost = False
        self.face_seen = 0           # about-faces seen (each swaps the eyes)
        self.rect_epoch = getattr(self, "rect_epoch", 0) + 1   # tells MaskWorker to reset its rectifier
        self.next_cap = 0.0
        self.mask_cap = None         # (wall time, cap, near cap) from the latest browser stereo mask
        self.cap_src = None
        self._view_R = None          # last forward-looking camera rotations (held during calibration)
        self.flags.update(rectify=True, mask=self.default_mask)  # don't let a comparison toggle leak into a new flight
        self.t = 0.0
        self.warp = False
        self.events.clear()
        self.events.append("Ready: press Start / Enter to launch")

    def on_rectify(self, res: RectifyResult, S: np.ndarray):
        """Latest feature-rectifier estimate on the browser's raw frames (call with self.lock)."""
        now = time.monotonic()
        self.rect_t = now
        self.lock_info = (bool(res.ok), int(res.inliers), float(res.resid_vert_px))
        if res.ok or self.lock_ok_t < 0:
            self.rect_S = S              # without lock the rectifier holds its last estimate
        if res.ok:
            self.lock_ok_t = now

    # ------------------------------------------------------------------ input
    def handle(self, msg: dict):
        with self.lock:
            kind = msg.get("type")
            if kind == "axes":
                for k in self.axes:
                    self.axes[k] = float(np.clip(msg.get(k, 0.0), -1.0, 1.0))
            elif kind == "cmd":
                self.pending.append({k: v for k, v in msg.get("cmd", {}).items() if k in ONE_SHOT})
            elif kind == "toggle" and msg.get("flag") == "mask":
                self.flags["mask"] = MASK_MODES[(MASK_MODES.index(self.flags["mask"]) + 1) % len(MASK_MODES)]
            elif kind == "toggle" and msg.get("flag") in self.flags:
                self.flags[msg["flag"]] = not self.flags[msg["flag"]]
            elif kind == "fault":
                v = self.backend.vehicles[self.ctrl.eyes["LR".index(msg.get("vehicle", "R"))]]   # by eye
                v.healthy = not v.healthy
                self.events.append(f"fault injection: {msg.get('vehicle', 'R')} healthy={v.healthy}")
            elif kind == "gimbal_kick" and not self.sitl:
                # Test lock loss: knock the right camera 7 deg in roll, beyond what the feature
                # rectifier accepts (5 deg); press again to restore.
                g = self.backend.vehicles[self.ctrl.eyes[1]].gimbal   # the right eye's drone
                on = not getattr(g, "kicked", False)
                g.kicked = on
                g.bias[2] += GIMBAL_KICK_DEG if on else -GIMBAL_KICK_DEG
                self.events.append(f"right gimbal {'knocked ' + str(GIMBAL_KICK_DEG) + ' deg in roll' if on else 'restored'}")
            elif kind == "reset":
                self.reset_req = True

    def _pilot(self) -> PilotInput:
        with self.lock:
            a = dict(self.axes)
            cmds, self.pending = self.pending, []
        p = PilotInput(v_forward=a["fwd"] * MAX_SPEED, v_right=a["right"] * MAX_SPEED, v_up=a["up"] * MAX_CLIMB)
        if abs(a["pitch"]) > 0.02:
            p.view_pitch_deg = self.ctrl.view_pitch + a["pitch"] * PITCH_RATE * self.cfg.sim.dt
        for c in cmds:
            if "rotate_deg" in c:
                p.rotate_deg = (p.rotate_deg or 0.0) + float(c["rotate_deg"])
            if "baseline_delta" in c:
                base = p.baseline_m if p.baseline_m is not None else self.ctrl.baseline_target
                p.baseline_m = base + float(c["baseline_delta"])
            for k in ("start", "recover", "resume", "about_face"):
                if c.get(k):
                    setattr(p, k, True)
        return p

    # ------------------------------------------------------------------ loop
    def run(self):
        dt = self.cfg.sim.dt
        wall0 = time.monotonic()
        while not self.stop.is_set():
            if self.reset_req:
                self.reset_req = False
                self._new_flight()
                wall0 = time.monotonic()
            pilot = self._pilot()
            if pilot.start and self.ctrl.mode == Mode.IDLE:
                self.events.append("launching..." + (" (fast start)" if self.fast_start else ""))
                self.backend.launch()
                self.warp = self.fast_start
            states = self.backend.states()
            self._measure_view(states)
            out = self.ctrl.update(self.t, dt, pilot, states)
            for e in out.events:
                self.events.append(e.strip())
            self.backend.step(dt, out.left, out.right)
            if out.land_now:
                self.backend.land()
            self._publish(out, states)
            self.t += dt
            if self.warp and (out.mode == Mode.STEREO or out.mode == Mode.HOLD or self.t > 600.0):
                self.warp = False   # first stereo (or trouble): back to real time
                wall0 = time.monotonic() - self.t
            if self.warp:
                continue
            if not self.sitl:  # SITL paces itself to its own clock
                lag = wall0 + self.t - time.monotonic()
                if lag > 0:
                    time.sleep(lag)
                elif lag < -0.5:
                    wall0 = time.monotonic() - self.t  # fell behind; don't try to catch up

    def _measure_view(self, states):
        """Baseline cap from the view (R4), once a second: disparities the stereo matcher
        would measure on the current view, from the sim depth sensor."""
        if not self.cfg.controller.view_cap or self.t < self.next_cap or self.ctrl.mode not in self.ctrl.CAP_MODES:
            return
        from .viewcap import ViewSensor, baseline_cap
        if getattr(self, "sensor", None) is None:
            c = self.cfg.camera
            self.sensor = ViewSensor(self.terrain, c.hfov_deg, c.width, c.height)
        self.next_cap = self.t + 1.0
        with self.lock:
            mc = self.mask_cap
        if mc is not None and time.monotonic() - mc[0] < MASK_CAP_MAX_AGE_S:
            # From the browser's stereo masks: the stereo matcher's own disparities, as on hardware.
            self.cap_src = "mask"
            self.ctrl.set_view_cap(mc[1], mc[2])
            return
        self.cap_src = "sensor"
        cp = self.backend.camera_poses()
        c0, c1 = cp[self.ctrl.eyes[0]], cp[self.ctrl.eyes[1]]    # left eye, right eye
        b_est = float(np.linalg.norm(states[0].pos - states[1].pos))
        disp = self.sensor.disparities(c0.pos, cam_rotation(c0.yaw_deg, c0.pitch_deg, c0.roll_deg), c1.pos)
        cc, w = self.cfg.controller, self.cfg.camera.width
        self.ctrl.set_view_cap(baseline_cap(disp, b_est, w, self.cfg.comfort, cc.view_cap_masked_frac),
                               baseline_cap(disp, b_est, w, self.cfg.comfort, cc.near_2d_masked_frac))

    def _publish(self, out, states):
        cfg = self.cfg
        cp = self.backend.camera_poses()
        cams = [cp[out.eyes[0]], cp[out.eyes[1]]]      # left eye, right eye (an about-face swaps them)
        if out.face_count != self.face_seen:
            # The eyes just swapped drones: nothing measured on the old pair carries over.
            self.face_seen = out.face_count
            if self._view_R is not None:
                self._view_R = self._view_R[::-1]
            with self.lock:
                self.rect_S, self.rect_t, self.lock_ok_t = np.eye(3), -1e9, -1e9
                self.lock_info = (False, 0, float("inf"))
                self.mask_cap = None
                self.rect_epoch += 1
        Rs = [cam_rotation(c.yaw_deg, c.pitch_deg, c.roll_deg) for c in cams]
        # During yaw calibration the gimbals pan 90 deg to sight each other's strobe. Like a
        # real ground station, hold the last forward view instead of swinging the 2D feed.
        if (out.mode == Mode.CALIBRATING or out.sighting) and self._view_R is not None:
            Rs = list(self._view_R)
        else:
            self._view_R = Rs
        now = time.monotonic()
        with self.lock:
            rect_t, lock_ok_t, S, lock_info = self.rect_t, self.lock_ok_t, self.rect_S, self.lock_info
        live_rect = now - rect_t < RECT_MAX_AGE_S
        if live_rect:
            # R7: the right eye is the raw camera corrected by the feature rectifier's estimate.
            R_right_rect = Rs[1] @ S.T
        else:
            # No browser frames: ideal rectification with a slow random walk of a few
            # hundredths of a degree.
            self.rect_err = 0.995 * self.rect_err + self.rng.normal(0, 0.003, 3)
            R_right_rect = Rs[0] @ small_rotation(*np.radians(self.rect_err))
        # Lost lock: fade to 2D until it comes back (as the ground station would).
        lost = live_rect and not lock_info[0] and now - lock_ok_t > LOCK_GRACE_S and out.stereo_alpha > 0
        if lost != self.lock_lost:
            self.lock_lost = lost
            self.events.append(f"{self.t:.2f}s " + (f"rectifier lost lock ({lock_info[1]} matches): showing 2D"
                                                     if lost else "rectifier lock regained"))
        step = self.cfg.sim.dt
        if lost:
            self.lock_alpha = max(0.0, self.lock_alpha - step / LOCK_FADE_OUT_S)
        elif out.stereo_alpha == 0:
            self.lock_alpha = 1.0
        else:
            self.lock_alpha = min(1.0, self.lock_alpha + step / LOCK_FADE_IN_S)
        f = out.formation
        mid = (states[0].pos + states[1].pos) / 2
        agl = float(mid[2] - self.terrain.height(mid[0], mid[1]))
        b_est = float(np.linalg.norm(states[0].pos - states[1].pos))
        mag = cfg.comfort.display_hfov_deg / cfg.camera.hfov_deg
        max_rad = math.radians(cfg.comfort.max_crossed_disparity_deg) / mag
        e_lim = -math.degrees(math.atan2(max(agl, 1.0), max(b_est, 1.0) / max_rad))
        pl, pr = self.backend.true_positions()
        with self.lock:
            flags = dict(self.flags)
            events = list(self.events)
            self.mask_ctx = (agl, b_est)
        snap = {
            "t": round(self.t, 3),
            "mode": out.mode.value, "alpha": out.stereo_alpha * self.lock_alpha, "mono": out.mono_source,
            "frames": out.stereo_alpha > 0,   # browser: send frames for the rectifier and mask
            "face": out.face_count,           # browser: don't interpolate poses across an eye swap
            "lock": {"live": live_rect, "ok": lock_info[0], "inliers": lock_info[1],
                     "resid": round(lock_info[2], 2) if math.isfinite(lock_info[2]) else None,
                     "lost": self.lock_lost},
            "heading": f.heading_deg, "baseline": f.baseline_m, "baseline_target": self.ctrl.baseline_target,
            "view_cap": out.view_cap_m if math.isfinite(out.view_cap_m) else None,
            "view_cap_src": self.cap_src,
            "speed_frac": out.speed_frac, "lag": out.lag_m,
            "sep": float(np.linalg.norm(pl - pr)), "agl": agl, "view_pitch": self.ctrl.view_pitch,
            "cams": [{"pos": c.pos.tolist(), "R": R.T.flatten().tolist()} for c, R in zip(cams, Rs)],
            "right_rect_R": R_right_rect.T.flatten().tolist(),
            "e_lim_deg": e_lim, "conv_margin_deg": 0.05,
            "hfov": cfg.camera.hfov_deg, "flags": flags, "events": events,
            "healthy": [s.healthy for s in states], "sitl": self.sitl,
        }
        with self.lock:
            self.seq += 1
            self.snapshot = snap


# ---------------------------------------------------------------------- terrain assets
def terrain_assets(T: Terrain) -> dict[str, bytes]:
    n = T.heights.shape[0]
    alb = (np.clip(T.albedo, 0, 1) * 255).astype(np.uint8)[..., ::-1]
    det = (np.clip(T.detail, 0, 1) * 255).astype(np.uint8)
    meta = {"n": n, "cell": T.cell, "origin": T.origin, "water_level": T.water_level,
            "hmax": float(T.heights.max()), "detail_n": T.detail.shape[0]}
    return {
        "meta.json": json.dumps(meta).encode(),
        "height.bin": T.heights.astype("<f4").tobytes(),
        "albedo.png": cv2.imencode(".png", alb)[1].tobytes(),
        "detail.png": cv2.imencode(".png", det)[1].tobytes(),
    }


# ---------------------------------------------------------------------- web server
def make_app(session: LiveSession, assets: dict[str, bytes], masker: MaskWorker):
    from aiohttp import WSMsgType, web

    async def index(_):
        return web.FileResponse(VIEWER_DIR / "index.html")

    async def terrain(req):
        name = req.match_info["name"]
        if name not in assets:
            raise web.HTTPNotFound()
        ctype = {"json": "application/json", "bin": "application/octet-stream", "png": "image/png"}[name.rsplit(".", 1)[1]]
        return web.Response(body=assets[name], content_type=ctype)

    async def ws_handler(req):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(req)

        async def sender():
            last = -1
            while not ws.closed:
                with session.lock:
                    seq, snap = session.seq, session.snapshot
                if snap is not None and seq != last:
                    last = seq
                    await ws.send_str(json.dumps(snap))
                await asyncio.sleep(1 / 120)

        loop = asyncio.get_running_loop()
        frame = {"data": None}
        ready = asyncio.Event()

        async def mask_loop():
            # Eye frames for the stereo ground mask are computed here, never in the receive
            # loop, so pilot input is never queued behind them. Only the newest frame is kept.
            while not ws.closed:
                await ready.wait()
                ready.clear()
                data, frame["data"] = frame["data"], None
                if data is None:
                    continue
                try:
                    reply, job = await loop.run_in_executor(None, masker.compute, data)
                except (ValueError, KeyError, TypeError, struct.error) as e:
                    reply, job = pack({"error": str(e)}), None
                if not ws.closed:
                    await ws.send_bytes(reply)
                if job is not None:
                    loop.run_in_executor(None, masker.score, job)

        tasks = [asyncio.create_task(sender()), asyncio.create_task(mask_loop())]
        try:
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    try:
                        session.handle(json.loads(msg.data))
                    except (ValueError, KeyError, TypeError):
                        pass
                elif msg.type == WSMsgType.BINARY:
                    frame["data"] = msg.data
                    ready.set()
        finally:
            for t in tasks:
                t.cancel()
        return ws

    async def maskstats(_):
        return web.json_response(masker.summary())

    app = web.Application()
    app.router.add_get("/", index)
    app.router.add_get("/terrain/{name}", terrain)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/maskstats", maskstats)

    async def state(_):   # server clock, e.g. to measure how far a browser's view trails it
        cap = session.ctrl.view_cap
        return web.json_response({"t": session.t, "mode": session.ctrl.mode.value,
                                  "view_cap": cap if math.isfinite(cap) else None, "view_cap_src": session.cap_src})
    app.router.add_get("/state", state)
    app.router.add_static("/static/", VIEWER_DIR)
    return app


def main(argv=None):
    ap = argparse.ArgumentParser(description="Real-time hyperstereo viewer server.")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 to view from another device")
    ap.add_argument("--sitl", action="store_true")
    ap.add_argument("--heading", type=float, default=0.0)
    ap.add_argument("--baseline", type=float, default=50.0)
    ap.add_argument("--hfov", type=float, default=60.0, help="camera horizontal FOV, deg")
    ap.add_argument("--display-hfov", type=float, default=None, help="headset horizontal FOV, deg")
    ap.add_argument("--wind", type=float, default=None)
    ap.add_argument("--rtk", action="store_true")
    ap.add_argument("--mask", choices=MASK_MODES, default="stereo",
                    help="initial ground mask (M cycles): stereo = measured from the eye pair, flat = flat ground")
    ap.add_argument("--no-view-cap", action="store_true", help="don't cap the baseline from the view (R4)")
    ap.add_argument("--no-near-2d", action="store_true",
                    help="stay in stereo even when the view is too near at the minimum baseline")
    ap.add_argument("--no-speed-leash", action="store_true",
                    help="don't slow the formation when the drones fall behind their slots")
    ap.add_argument("--max-airspeed", type=float, default=None,
                    help="built-in sim: drones' top airspeed, m/s (default 15; SITL's quad ~10.5)")
    ap.add_argument("--fast-start", action="store_true",
                    help="built-in sim: fly launch, assembly and calibration faster than real time, "
                         "so Start reaches stereo in a second or two")
    ap.add_argument("--mask-check", action="store_true",
                    help="score every live stereo mask against ground truth (GET /maskstats)")
    a = ap.parse_args(argv)

    from aiohttp import web
    cfg = Config()
    cfg.camera.hfov_deg = a.hfov
    if a.display_hfov:
        cfg.comfort.display_hfov_deg = a.display_hfov
    if a.wind is not None:
        cfg.sim.wind_mean = (0.0, a.wind, 0.0)
    if a.rtk:
        cfg.sim.gps_sigma_m = 0.02
    else:
        # Mutual-sighting yaw calibration needs RTK; with ~1 m GPS (sim or SITL's
        # SIM_GPS_NOISE) it would mis-point the gimbals by up to ~2 deg.
        cfg.controller.calibrate = False
        print("note: yaw calibration off without --rtk")
    if a.no_view_cap:
        cfg.controller.view_cap = False
    if a.no_near_2d:
        cfg.controller.near_2d = False
    if a.no_speed_leash:
        cfg.controller.speed_leash = False
    if a.max_airspeed is not None:
        cfg.sim.max_airspeed_mps = a.max_airspeed
    if a.sitl:
        from .runner import SITL_POS_LAG_S
        cfg.controller.calib_lag_s = SITL_POS_LAG_S
    print("generating terrain...")
    T = Terrain.generate()
    if a.fast_start and a.sitl:
        print("note: --fast-start only applies to the built-in sim (use start_sitl.sh's speed-up)")
    session = LiveSession(cfg, a.sitl, a.heading, a.baseline, T, a.mask, a.fast_start)
    masker = MaskWorker(session, a.mask_check)
    th = threading.Thread(target=session.run, daemon=True)
    th.start()
    print(f"viewer: http://{'localhost' if a.host in ('127.0.0.1', '0.0.0.0') else a.host}:{a.port}")
    try:
        web.run_app(make_app(session, terrain_assets(T), masker), host=a.host, port=a.port, print=None)
    finally:
        session.stop.set()
        if masker.stats["frames"]:
            print("stereo mask:", json.dumps(masker.summary()))


if __name__ == "__main__":
    main()
