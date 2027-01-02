// Hyperstereo live viewer: renders both drone cameras from streamed true poses,
// applies rectification / convergence / ground mask, and sends pilot input.
import * as THREE from '/static/vendor/three.module.min.js';

const params = new URLSearchParams(location.search);
const $ = (id) => document.getElementById(id);
const status = $('status');
// cross = side by side with halves swapped (right camera on the left) for cross-eyed free viewing
const VIEWS = ['sbs', 'anaglyph', 'mono', 'cross'];
const isSplit = () => view === 'sbs' || view === 'cross';
let view = 'sbs';
try { view = localStorage.getItem('hs.view') || view; } catch (e) { /* storage unavailable */ }
if (params.get('view')) view = params.get('view');
if (!VIEWS.includes(view)) view = 'sbs';

// NEU (north, east, up; left-handed) -> three.js (x=east, y=up, z=-north; right-handed)
const toThree = (n, e, u) => new THREE.Vector3(e, u, -n);
const vecFrom = (a, i) => toThree(a[i], a[i + 1], a[i + 2]);

// ---------------------------------------------------------------- renderer
const canvas = $('c');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: false });
renderer.outputColorSpace = THREE.LinearSRGBColorSpace;  // shading matches the offline renderer
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.autoClear = true;

// ---------------------------------------------------------------- terrain
const meta = await (await fetch('/terrain/meta.json')).json();
const H = new Float32Array(await (await fetch('/terrain/height.bin')).arrayBuffer());
const loader = new THREE.TextureLoader();
const [albedo, detail] = await Promise.all(['/terrain/albedo.png', '/terrain/detail.png'].map((u) => loader.loadAsync(u)));
for (const t of [albedo, detail]) { t.flipY = false; t.colorSpace = THREE.NoColorSpace; t.needsUpdate = true; }
albedo.anisotropy = renderer.capabilities.getMaxAnisotropy();
detail.wrapS = detail.wrapT = THREE.RepeatWrapping;

function buildTerrain() {
  const n = meta.n, cell = meta.cell, o = meta.origin;
  const step = Math.max(1, parseInt(params.get('lod') || '1', 10));
  const m = Math.floor((n - 1) / step) + 1;
  const pos = new Float32Array(m * m * 3), nrm = new Float32Array(m * m * 3), uv = new Float32Array(m * m * 2);
  const h = (i, j) => H[Math.min(n - 1, Math.max(0, i)) * n + Math.min(n - 1, Math.max(0, j))];
  for (let a = 0; a < m; a++) {
    for (let b = 0; b < m; b++) {
      const i = a * step, j = b * step, k = a * m + b;
      pos[3 * k] = o + j * cell; pos[3 * k + 1] = h(i, j); pos[3 * k + 2] = -(o + i * cell);
      const dhdN = (h(i + 1, j) - h(i - 1, j)) / (2 * cell), dhdE = (h(i, j + 1) - h(i, j - 1)) / (2 * cell);
      const l = Math.hypot(dhdE, 1, dhdN);
      nrm[3 * k] = -dhdE / l; nrm[3 * k + 1] = 1 / l; nrm[3 * k + 2] = dhdN / l;
      uv[2 * k] = j / (n - 1); uv[2 * k + 1] = i / (n - 1);
    }
  }
  const idx = new Uint32Array((m - 1) * (m - 1) * 6);
  let q = 0;
  for (let a = 0; a < m - 1; a++) for (let b = 0; b < m - 1; b++) {
    const k = a * m + b;
    idx.set([k, k + 1, k + m, k + 1, k + m + 1, k + m], q); q += 6;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
  g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  g.setIndex(new THREE.BufferAttribute(idx, 1));
  return g;
}

const SUN = toThree(-0.4, 0.5, 0.75).normalize();
const terrainMat = new THREE.ShaderMaterial({
  side: THREE.DoubleSide,
  uniforms: {
    albedo: { value: albedo }, detail: { value: detail }, sunDir: { value: SUN },
    camPos: { value: new THREE.Vector3() }, haze: { value: new THREE.Color(0.74, 0.80, 0.88) },
    eLim: { value: -0.1 }, maskOn: { value: 1 }, waterLevel: { value: meta.water_level },
    detailScale: { value: 3 * meta.detail_n },
  },
  vertexShader: `
    varying vec3 vW; varying vec3 vN; varying vec2 vUv;
    void main() {
      vUv = uv; vN = normal;
      vec4 w = modelMatrix * vec4(position, 1.0); vW = w.xyz;
      gl_Position = projectionMatrix * viewMatrix * w;
    }`,
  fragmentShader: `
    uniform sampler2D albedo, detail; uniform vec3 sunDir, camPos, haze;
    uniform float eLim, maskOn, waterLevel, detailScale;
    varying vec3 vW; varying vec3 vN; varying vec2 vUv;
    void main() {
      vec3 a = texture2D(albedo, vUv).rgb;
      float d = vW.y <= waterLevel + 0.05 ? 1.0 : texture2D(detail, vec2(vW.x, -vW.z) / detailScale).r;
      float light = 0.35 + 0.75 * max(dot(normalize(vN), sunDir), 0.0);
      vec3 col = a * d * light;
      float dist = length(vW - camPos);
      col = mix(col, haze, 1.0 - exp(-dist / 9000.0));
      // Ground mask: parallax of near ground exceeds the comfort limit -> dim it.
      float elev = asin(clamp((vW.y - camPos.y) / dist, -1.0, 1.0));
      float m = maskOn * clamp((eLim - elev) / 0.01745 + 0.5, 0.0, 1.0);
      float g = dot(col, vec3(0.3333));
      col = mix(col, vec3(0.25 * g) + 0.15 * col, m);
      gl_FragColor = vec4(col, 1.0);
    }`,
});

// Sky drawn as a camera-centred dome: depends on direction only, so it sits at optical infinity.
const skyMat = new THREE.ShaderMaterial({
  side: THREE.BackSide, depthWrite: false, depthTest: false,
  uniforms: { sunDir: { value: SUN } },
  vertexShader: `varying vec3 vD; void main(){ vD = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`,
  fragmentShader: `
    uniform vec3 sunDir; varying vec3 vD;
    void main() {
      vec3 d = normalize(vD); float e = clamp(d.y, 0.0, 1.0); float k = pow(1.0 - e, 3.0);
      vec3 col = vec3(0.78,0.84,0.92) * k + vec3(0.38,0.55,0.85) * (1.0 - k);
      col += pow(max(dot(d, sunDir), 0.0), 200.0) * vec3(1.0, 0.95, 0.8);
      gl_FragColor = vec4(col, 1.0);
    }`,
});

const scene = new THREE.Scene();
const sky = new THREE.Mesh(new THREE.SphereGeometry(1000, 32, 16), skyMat);
sky.renderOrder = -1; sky.frustumCulled = false;
scene.add(sky);
const terrain = new THREE.Mesh(buildTerrain(), terrainMat);
terrain.frustumCulled = false;
scene.add(terrain);

// ---------------------------------------------------------------- eyes and composite
const cams = [new THREE.PerspectiveCamera(40, 1, 2, 40000), new THREE.PerspectiveCamera(40, 1, 2, 40000)];
for (const c of cams) c.matrixAutoUpdate = false;
const rts = [new THREE.WebGLRenderTarget(4, 4), new THREE.WebGLRenderTarget(4, 4)];
// Small copies of both eyes, read back for the stereo ground mask.
// A mask is used until it's MASK_MAX_AGE_MS old (since capture), or until the baseline has
// changed by MASK_MAX_DB since capture (disparity scales with it); then the flat-ground mask
// takes over. Rotation since capture is re-projected; forward motion moves the boundary by
// only ~0.05 deg/s. A request unanswered for MASK_TIMEOUT_MS is given up and a new one sent.
const MASK_W = 480, MASK_PERIOD_MS = 100, MASK_MAX_AGE_MS = 1500, MASK_MAX_DB = 0.05, MASK_TIMEOUT_MS = 2000;
const aRts = [new THREE.WebGLRenderTarget(4, 4), new THREE.WebGLRenderTarget(4, 4)];
let maskW = 4, maskH = 4;

// Stereo ground mask: one 8-bit texture per eye, measured by the server from a small
// read-back copy of both eyes (see live.py). Rows arrive bottom-up, matching GL texture rows.
function maskTexture() {
  const t = new THREE.DataTexture(new Uint8Array(16), 4, 4, THREE.RedFormat, THREE.UnsignedByteType);
  t.minFilter = t.magFilter = THREE.LinearFilter; t.flipY = false; t.needsUpdate = true;
  return t;
}
const maskTex = [maskTexture(), maskTexture()];

const compMat = new THREE.ShaderMaterial({
  depthTest: false, depthWrite: false,
  uniforms: { tL: { value: rts[0].texture }, tR: { value: rts[1].texture }, mode: { value: 0 },
              alpha: { value: 0 }, monoR: { value: 0 },
              mL: { value: maskTex[0] }, mR: { value: maskTex[1] }, useMask: { value: 0 },
              // Per eye: rotation from the current camera to the capture camera (view space),
              // and (fx, fy, shift) of the projection now and at capture, in NDC units.
              capM0: { value: new THREE.Matrix3() }, capM1: { value: new THREE.Matrix3() },
              nowP0: { value: new THREE.Vector3(1, 1, 0) }, nowP1: { value: new THREE.Vector3(1, 1, 0) },
              capP0: { value: new THREE.Vector3(1, 1, 0) }, capP1: { value: new THREE.Vector3(1, 1, 0) } },
  vertexShader: `varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }`,
  fragmentShader: `
    uniform sampler2D tL, tR, mL, mR; uniform int mode, monoR; uniform float alpha, useMask;
    uniform mat3 capM0, capM1; uniform vec3 nowP0, nowP1, capP0, capP1; varying vec2 vUv;
    // The mask was measured on frames rendered a few frames ago: re-project it by the camera
    // rotation since then (translation is negligible against ground hundreds of metres away).
    float maskAt(sampler2D m, mat3 capM, vec3 nowP, vec3 capP, vec2 uv) {
      vec2 ndc = uv * 2.0 - 1.0;
      vec3 c = capM * vec3((ndc.x - nowP.z) / nowP.x, ndc.y / nowP.y, -1.0);
      if (c.z >= 0.0) return 0.0;
      vec2 uc = vec2(capP.x * c.x / -c.z + capP.z, capP.y * c.y / -c.z) * 0.5 + 0.5;
      if (any(lessThan(uc, vec2(0.0))) || any(greaterThan(uc, vec2(1.0)))) return 0.0;
      return texture2D(m, uc).r;
    }
    vec3 dimmed(vec3 col, float m) {
      float g = dot(col, vec3(0.3333));
      return mix(col, vec3(0.25 * g) + 0.15 * col, m);
    }
    vec3 eye(int which, vec2 uv) {
      vec3 L = texture2D(tL, uv).rgb, R = texture2D(tR, uv).rgb;
      if (useMask > 0.5) {
        L = dimmed(L, maskAt(mL, capM0, nowP0, capP0, uv));
        R = dimmed(R, maskAt(mR, capM1, nowP1, capP1, uv));
      }
      vec3 mono = monoR == 1 ? R : L;
      return mix(mono, which == 0 ? L : R, alpha);
    }
    void main() {
      vec3 c;
      if (mode == 0) c = vUv.x < 0.5 ? eye(0, vec2(vUv.x * 2.0, vUv.y)) : eye(1, vec2(vUv.x * 2.0 - 1.0, vUv.y));
      else if (mode == 1) {
        vec3 lum = vec3(0.299, 0.587, 0.114);
        float l = dot(eye(0, vUv), lum), r = dot(eye(1, vUv), lum);
        c = vec3(l, r, r);
      } else if (mode == 3) c = vUv.x < 0.5 ? eye(1, vec2(vUv.x * 2.0, vUv.y)) : eye(0, vec2(vUv.x * 2.0 - 1.0, vUv.y));
      else c = eye(0, vUv);
      gl_FragColor = vec4(c, 1.0);
    }`,
});
const compScene = new THREE.Scene();
const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), compMat);
quad.frustumCulled = false;
compScene.add(quad);
const compCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);

let eyeW = 1, eyeH = 1;
function resize() {
  const w = window.innerWidth, h = window.innerHeight;
  renderer.setSize(w, h, false);
  const pr = renderer.getPixelRatio();
  eyeW = Math.max(1, Math.round((isSplit() ? w / 2 : w) * pr));
  eyeH = Math.max(1, Math.round(h * pr));
  for (const rt of rts) rt.setSize(eyeW, eyeH);
  maskW = MASK_W;
  maskH = Math.max(120, Math.min(540, Math.round(MASK_W * eyeH / eyeW)));
  for (const rt of aRts) rt.setSize(maskW, maskH);
}
window.addEventListener('resize', resize);
resize();

// Camera pose in three.js space from an NEU position and camera axes (x right, y down, z fwd).
const _m = new THREE.Matrix4();
function poseFrom(pos, Rcols) {
  const right = vecFrom(Rcols, 0), down = vecFrom(Rcols, 3), fwd = vecFrom(Rcols, 6);
  _m.makeBasis(right, down.negate(), fwd.negate());
  return { p: toThree(pos[0], pos[1], pos[2]), q: new THREE.Quaternion().setFromRotationMatrix(_m) };
}

function placeCamera(cam, pose, hfovDeg, shiftNdc) {
  cam.matrix.compose(pose.p, pose.q, new THREE.Vector3(1, 1, 1));
  cam.matrixWorldNeedsUpdate = true;
  const aspect = eyeW / eyeH;
  cam.aspect = aspect;
  cam.fov = 2 * Math.atan(Math.tan(hfovDeg * Math.PI / 360) / aspect) * 180 / Math.PI;
  cam.updateProjectionMatrix();
  cam.projectionMatrix.elements[8] = -shiftNdc;  // horizontal image shift (convergence)
  cam.projectionMatrixInverse.copy(cam.projectionMatrix).invert();
}

// Snapshots arrive at the sim rate (50 Hz); headsets refresh at 60-90 Hz. Render slightly in
// the past and interpolate between the two snapshots around that time, so motion stays smooth.
const RENDER_DELAY = 0.05;
const buf = [];
let clockOffset = null;
function onSnapshot(s) {
  const now = performance.now() / 1000;
  if (buf.length && s.t < buf[buf.length - 1].s.t - 0.5) { buf.length = 0; clockOffset = null; }  // new flight
  const off = s.t - now;
  if (clockOffset === null || off > clockOffset) clockOffset = off; else clockOffset += (off - clockOffset) * 0.01;

  buf.push({ s, L: poseFrom(s.cams[0].pos, s.cams[0].R), R: poseFrom(s.cams[1].pos, s.cams[1].R),
             Rrect: poseFrom(s.cams[1].pos, s.right_rect_R) });
  while (buf.length > 30) buf.shift();
}
function lerpPose(a, b, f) {
  return { p: a.p.clone().lerp(b.p, f), q: a.q.clone().slerp(b.q, f) };
}
function sampleAt(now) {
  if (!buf.length) return null;
  const t = now / 1000 + clockOffset - RENDER_DELAY;
  let i = buf.length - 1;
  while (i > 0 && buf[i - 1].s.t > t) i--;
  const b = buf[i], a = i > 0 ? buf[i - 1] : b;
  const span = b.s.t - a.s.t;
  // Across an about-face the eyes swap drones: jump, don't slide a camera across the baseline.
  const f = a.s.face !== b.s.face ? 1 : span > 0 ? Math.min(1, Math.max(0, (t - a.s.t) / span)) : 1;
  return { s: f < 0.5 ? a.s : b.s, L: lerpPose(a.L, b.L, f), R: lerpPose(a.R, b.R, f), Rrect: lerpPose(a.Rrect, b.Rrect, f) };
}

// ---------------------------------------------------------------- networking
let snap = null, ws = null, connected = false;
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onopen = () => { connected = true; status.style.display = 'none'; maskPending = null; };
  ws.onmessage = (ev) => {
    if (typeof ev.data === 'string') { snap = JSON.parse(ev.data); window.__snapT = snap.t; window.__alpha = snap.alpha; onSnapshot(snap); } else onMask(ev.data);
  };
  ws.onclose = () => { connected = false; status.style.display = 'block';
    status.textContent = 'Disconnected from server, retrying…'; setTimeout(connect, 1000); };
}
connect();
const send = (o) => { if (connected) ws.send(JSON.stringify(o)); };

// ---------------------------------------------------------------- stereo ground mask
// Pose of a three.js camera as NEU position and camera axes (x right, y down, z forward).
const _e = new THREE.Matrix4();
function neuPose(cam) {
  const m = cam.matrixWorld.elements;  // columns: right, up, back, position (three.js space)
  const neu = (x, y, z) => [-z, x, y];
  return { pos: neu(m[12], m[13], m[14]),
           R: [neu(m[0], m[1], m[2]), neu(-m[4], -m[5], -m[6]), neu(-m[8], -m[9], -m[10])] };
}
const projP = (cam) => new THREE.Vector3(cam.projectionMatrix.elements[0], cam.projectionMatrix.elements[5],
                                         -cam.projectionMatrix.elements[8]);
let maskPending = null, maskSeq = 0, maskCap = null, maskTime = -1e9, maskInfo = { ms: 0, valid: 0, rtt: 0 };
let lastCapture = -1e9;
const captures = new Map();  // id -> capture poses, for replies that arrive after a timeout
const pix = [new Uint8Array(0), new Uint8Array(0)];

// Frames for the server: the left eye as displayed and the right camera's *raw* view (R7: the
// server runs the feature rectifier on it, as on hardware). The stereo mask comes back in
// the displayed (rectified) right eye's coordinates, so the capture records that pose.
function captureMask(now, hfov, baseline, rawR, wantMask) {
  const n = maskW * maskH, hdr = { id: ++maskSeq, w: maskW, h: maskH, hfov, shift_ndc: [], RL: null, RR: null,
                                   raw: true, mask: wantMask };
  const msg = new Uint8Array(2 * n);
  const cap = { id: hdr.id, R: [], P: [], B: baseline };
  terrainMat.uniforms.maskOn.value = 0;
  const shown = cams[1].matrix.clone();
  for (let i = 0; i < 2; i++) {
    const c = cams[i];
    cap.R.push(new THREE.Matrix3().setFromMatrix4(_e.extractRotation(c.matrixWorld)));
    cap.P.push(projP(c));
    if (i === 1) {   // raw right camera: same position, unrectified orientation
      c.matrix.compose(rawR.p, rawR.q, new THREE.Vector3(1, 1, 1));
      c.updateMatrixWorld(true);
    }
    sky.position.setFromMatrixPosition(c.matrixWorld); sky.updateMatrixWorld(true);
    terrainMat.uniforms.camPos.value.setFromMatrixPosition(c.matrixWorld);
    renderer.setRenderTarget(aRts[i]);
    renderer.render(scene, c);
    if (pix[i].length !== 4 * n) pix[i] = new Uint8Array(4 * n);
    renderer.readRenderTargetPixels(aRts[i], 0, 0, maskW, maskH, pix[i]);
    const p = pix[i], off = i * n;
    for (let j = 0; j < n; j++) msg[off + j] = (77 * p[4 * j] + 150 * p[4 * j + 1] + 29 * p[4 * j + 2]) >> 8;
    const pose = neuPose(c);
    if (i === 0) { hdr.posL = pose.pos; hdr.RL = pose.R; } else { hdr.posR = pose.pos; hdr.RR = pose.R; }
    hdr.shift_ndc.push(-c.projectionMatrix.elements[8]);
  }
  cams[1].matrix.copy(shown); cams[1].updateMatrixWorld(true);
  renderer.setRenderTarget(null);
  const h = new TextEncoder().encode(JSON.stringify(hdr));
  const out = new Uint8Array(4 + h.length + msg.length);
  new DataView(out.buffer).setUint32(0, h.length, true);
  out.set(h, 4); out.set(msg, 4 + h.length);
  ws.send(out.buffer);
  cap.sent = now;
  captures.set(cap.id, cap);
  for (const id of captures.keys()) if (id < cap.id - 8) captures.delete(id);
  maskPending = cap;
  lastCapture = now;
}

function onMask(buf) {
  const n0 = new DataView(buf).getUint32(0, true);
  const hdr = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, n0)));
  if (maskPending && maskPending.id === hdr.id) maskPending = null;
  if (hdr.nomask) return;   // frame was for the rectifier only
  const cap = captures.get(hdr.id);
  if (hdr.error || !cap || (maskCap && cap.id <= maskCap.id)) return;  // unknown or older than the one shown
  const n = hdr.w * hdr.h;
  for (let i = 0; i < 2; i++) {
    const t = maskTex[i];
    if (t.image.width !== hdr.w || t.image.height !== hdr.h) {
      t.dispose();
      t.image = { data: new Uint8Array(n), width: hdr.w, height: hdr.h };
    }
    t.image.data.set(new Uint8Array(buf, 4 + n0 + i * n, n));
    t.needsUpdate = true;
  }
  maskCap = cap;
  maskTime = cap.sent;   // age is counted from capture
  maskInfo = { ms: hdr.ms, valid: hdr.valid, rtt: performance.now() - cap.sent };
  window.__mask = { frames: (window.__mask?.frames || 0) + 1, ...maskInfo };
}

const _now = new THREE.Matrix3();
function applyMaskUniforms() {
  const u = compMat.uniforms;
  for (let i = 0; i < 2; i++) {
    _now.setFromMatrix4(_e.extractRotation(cams[i].matrixWorld));
    u[`capM${i}`].value.copy(maskCap.R[i]).transpose().multiply(_now);
    u[`nowP${i}`].value.copy(projP(cams[i]));
    u[`capP${i}`].value.copy(maskCap.P[i]);
  }
}

// ---------------------------------------------------------------- input
const keys = new Set();
const KEY_CMDS = {
  KeyQ: { rotate_deg: -45 }, KeyE: { rotate_deg: 45 }, KeyZ: { rotate_deg: -90 }, KeyC: { rotate_deg: 90 },
  ArrowUp: { baseline_delta: 5 }, ArrowDown: { baseline_delta: -5 },
  PageUp: { baseline_delta: 25 }, PageDown: { baseline_delta: -25 },
  Enter: { start: true }, Backspace: { recover: true }, KeyH: { resume: true }, KeyB: { about_face: true },
};
window.addEventListener('keydown', (e) => {
  if (e.repeat) return;
  keys.add(e.code);
  if (KEY_CMDS[e.code]) { send({ type: 'cmd', cmd: KEY_CMDS[e.code] }); e.preventDefault(); }
  else if (e.code === 'KeyT') send({ type: 'toggle', flag: 'rectify' });
  else if (e.code === 'KeyM') send({ type: 'toggle', flag: 'mask' });
  else if (e.code === 'KeyG') send({ type: 'fault', vehicle: 'R' });
  else if (e.code === 'KeyJ') send({ type: 'gimbal_kick' });
  else if (e.code === 'KeyN') send({ type: 'reset' });
  else if (e.code === 'KeyV') setView(VIEWS[(VIEWS.indexOf(view) + 1) % VIEWS.length]);
  else if (e.code === 'KeyX') setView(view === 'cross' ? 'sbs' : 'cross'); else if (e.code === 'KeyU') { hudOn = !hudOn; if (!hudOn) { hudL.innerHTML = ''; hudR.innerHTML = ''; } }
  else if (e.key === '?') $('help').classList.toggle('show');
});
function setView(v) {
  view = v;
  try { localStorage.setItem('hs.view', view); } catch (err) { /* ignore */ }
  resize();
  lastHud = 0;
}
window.addEventListener('keyup', (e) => keys.delete(e.code));
window.addEventListener('blur', () => keys.clear());
$('fs').addEventListener('click', () => document.documentElement.requestFullscreen?.());

const PAD_CMDS = { 4: { rotate_deg: -45 }, 5: { rotate_deg: 45 }, 14: { rotate_deg: -90 }, 15: { rotate_deg: 90 },
  12: { baseline_delta: 5 }, 13: { baseline_delta: -5 }, 3: { baseline_delta: 25 }, 0: { baseline_delta: -25 },
  9: { start: true }, 8: { recover: true }, 2: { resume: true }, 10: { about_face: true } };
let prevButtons = [];
const dz = (v) => (Math.abs(v) < 0.12 ? 0 : (v - Math.sign(v) * 0.12) / 0.88);
const k = (pos, neg) => (keys.has(pos) ? 1 : 0) - (keys.has(neg) ? 1 : 0);
let lastAxes = '', lastAxesSent = 0;

function pollInput(now) {
  let fwd = k('KeyW', 'KeyS'), right = k('KeyD', 'KeyA'), up = k('KeyR', 'KeyF'), pitch = k('KeyK', 'KeyI');
  const pad = [...(navigator.getGamepads?.() || [])].find((p) => p && p.connected);
  if (pad) {
    const ax = pad.axes, b = pad.buttons;
    fwd += -dz(ax[3] || 0); right += dz(ax[2] || 0); up += -dz(ax[1] || 0);
    pitch += (b[7]?.value || 0) - (b[6]?.value || 0);
    b.forEach((btn, i) => {
      if (btn.pressed && !prevButtons[i]) {
        if (PAD_CMDS[i]) send({ type: 'cmd', cmd: PAD_CMDS[i] });
        else if (i === 1) send({ type: 'toggle', flag: 'rectify' });
      }
    });
    prevButtons = b.map((btn) => btn.pressed);
  }
  const clamp = (v) => Math.max(-1, Math.min(1, v));
  const axes = { type: 'axes', fwd: clamp(fwd), right: clamp(right), up: clamp(up), pitch: clamp(pitch) };
  const s = JSON.stringify(axes);
  if (s !== lastAxes || now - lastAxesSent > 250) { send(axes); lastAxes = s; lastAxesSent = now; }
  return !!pad;
}

// ---------------------------------------------------------------- HUD
let maskLive = false;
const maskStat = { n: 0, live: 0 };  // frames in stereo-mask mode with a usable mask (exposed for tests)
window.__maskStat = maskStat;
function maskLabel(m) {
  if (m !== 'stereo') return m.toUpperCase();
  if (maskLive) return `STEREO (${maskInfo.ms.toFixed(0)} ms, ${maskInfo.rtt.toFixed(0)} ms round trip)`;
  return maskCap ? 'STEREO (stale, using flat)' : 'STEREO (flat until ready)';
}
function lockLabel(l) {
  if (!l || !l.live) return '';
  if (l.lost) return ` <b>NO LOCK</b> (${l.inliers})`;
  return l.ok ? ` lock ${l.inliers}` : ` lock? ${l.inliers}`;
}
const hudL = $('hudL'), hudR = $('hudR');
let hudOn = true;
function hud(s, padOn) {
  const flags = s.flags;
  const health = s.healthy.map((h, i) => `${'LR'[i]}:${h ? 'ok' : 'FAULT'}`).join(' ');
  const html = `<span class="mode">${s.mode}</span>  stereo <span class="bar"><i style="width:${(s.alpha * 100).toFixed(0)}%"></i></span>
B ${s.baseline.toFixed(0)} m (→${s.baseline_target.toFixed(0)}${s.view_cap !== null && s.view_cap < s.baseline_target ? `, view cap ${s.view_cap.toFixed(0)}${s.view_cap_src === 'sensor' ? ' (sim)' : ''}` : ''})  sep ${s.sep.toFixed(1)} m
hdg ${s.heading.toFixed(0)}°  AGL ${s.agl.toFixed(0)} m  pitch ${s.view_pitch.toFixed(1)}°${s.speed_frac < 0.99 ? `  <b>SPEED ${(s.speed_frac * 100).toFixed(0)}%</b> (lag ${s.lag.toFixed(0)} m)` : ''}
scale ×${(s.baseline / 0.063).toFixed(0)}  ${health}
rect ${flags.rectify ? 'ON' : 'OFF'}${lockLabel(s.lock)}  mask ${maskLabel(flags.mask)}  ${view === 'cross' ? 'CROSS-EYED' : view}  ${padOn ? 'pad' : 'keys'}  ${s.sitl ? 'SITL' : 'sim'}
${s.events.slice(-3).join('\n')}
press ? for controls`;
  const off = 6;  // px of crossed disparity per eye so the HUD floats in front of the scene
  hudL.innerHTML = html;
  if (isSplit()) {
    // Crossed disparity: the left-eye copy sits right of the right-eye copy. In cross view
    // the left half is seen by the right eye, so the offsets swap.
    const o = view === 'cross' ? -off : off;
    hudR.style.display = 'block'; hudR.innerHTML = html;
    hudL.style.left = `${12 + o}px`;
    hudR.style.left = `${window.innerWidth / 2 + 12 - o}px`;
  } else { hudR.style.display = 'none'; hudL.style.left = '12px'; }
}

// ---------------------------------------------------------------- frame loop
status.textContent = 'Connecting…';
let lastHud = 0;
function frame(now) {
  requestAnimationFrame(frame);
  const padOn = pollInput(now);
  const smp = sampleAt(now);
  if (!smp) return;
  const s = smp.s;
  const margin = s.conv_margin_deg / s.hfov;  // fraction of eye width
  const stereo = s.alpha > 0;
  // Left eye: true pose. Right eye: true position, rectified (left-aligned) orientation.
  const rectify = s.flags.rectify && !(s.mono === 'R' && s.alpha < 1);
  placeCamera(cams[0], smp.L, s.hfov, stereo ? margin : 0);
  placeCamera(cams[1], rectify ? smp.Rrect : smp.R, s.hfov, stereo ? -margin : 0);
  terrainMat.uniforms.eLim.value = s.e_lim_deg * Math.PI / 180;
  for (const c of cams) c.updateMatrixWorld(true);
  const wantStereoMask = s.flags.mask === 'stereo' && stereo;
  if (s.frames && connected) {   // stereo is up (or faded out only for lost lock)
    if (maskPending && now - maskPending.sent > MASK_TIMEOUT_MS) maskPending = null;  // lost reply
    if (!maskPending && now - lastCapture >= MASK_PERIOD_MS) captureMask(now, s.hfov, s.baseline, smp.R, wantStereoMask);
  }
  maskLive = wantStereoMask && maskCap !== null && now - maskTime < MASK_MAX_AGE_MS
    && Math.abs(s.baseline - maskCap.B) < MASK_MAX_DB * maskCap.B;
  if (wantStereoMask) { maskStat.n++; if (maskLive) maskStat.live++; }
  // Flat-ground mask in the terrain shader: chosen, or the fallback while no recent stereo mask.
  terrainMat.uniforms.maskOn.value = stereo && (s.flags.mask === 'flat' || (wantStereoMask && !maskLive)) ? 1 : 0;
  compMat.uniforms.useMask.value = maskLive ? 1 : 0;
  if (maskLive) applyMaskUniforms();
  for (let i = 0; i < 2; i++) {
    const c = cams[i];
    c.updateMatrixWorld(true);
    sky.position.setFromMatrixPosition(c.matrixWorld);
    sky.updateMatrixWorld(true);
    terrainMat.uniforms.camPos.value.setFromMatrixPosition(c.matrixWorld);
    renderer.setRenderTarget(rts[i]);
    renderer.render(scene, c);
  }
  renderer.setRenderTarget(null);
  compMat.uniforms.mode.value = VIEWS.indexOf(view);
  compMat.uniforms.alpha.value = s.alpha;
  compMat.uniforms.monoR.value = s.mono === 'R' ? 1 : 0;
  renderer.render(compScene, compCam);
  if (hudOn && now - lastHud > 100) { hud(s, padOn); lastHud = now; }
}
requestAnimationFrame(frame);
