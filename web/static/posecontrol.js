// Direct manipulation of a camera pose on the photo: camera maths plus pointer, wheel and keyboard handling.
// Camera JSON as in PROTOCOL.md: {lon, lat, alt, yaw, pitch, roll, hfov_deg, width, height}; yaw is the compass
// bearing, pitch up is positive, roll clockwise is positive. World frame here: x east, y north, z up.
import { DEG, R_EARTH, clamp, wrap180, wrap360, destination } from './geo.js';

// ---------- camera maths ----------
function basis(cam) {
  const y = cam.yaw * DEG, p = cam.pitch * DEG, r = cam.roll * DEG;
  const sy = Math.sin(y), cy = Math.cos(y), sp = Math.sin(p), cp = Math.cos(p);
  const f = [sy * cp, cy * cp, sp];
  const r0 = [cy, -sy, 0], u0 = [-sy * sp, -cy * sp, cp];
  const cr = Math.cos(r), sr = Math.sin(r);
  // A clockwise roll lowers the camera's right side and tilts its up vector to the right.
  const right = r0.map((v, i) => v * cr - u0[i] * sr);
  const up = u0.map((v, i) => v * cr + r0[i] * sr);
  return { f, right, up };
}
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const focalPx = (cam) => (cam.width / 2) / Math.tan((cam.hfov_deg * DEG) / 2);

/** World direction (unit) of the ray through working pixel (x, y). */
export function rayAt(cam, x, y) {
  const { f, right, up } = basis(cam), k = focalPx(cam);
  const a = (x - cam.width / 2) / k, b = -(y - cam.height / 2) / k;
  const d = [f[0] + a * right[0] + b * up[0], f[1] + a * right[1] + b * up[1], f[2] + a * right[2] + b * up[2]];
  const n = Math.hypot(...d);
  return d.map((v) => v / n);
}

/** Working pixel of a world direction, or null when it is behind the camera. */
export function pixelOf(cam, d) {
  const { f, right, up } = basis(cam), k = focalPx(cam), z = dot(d, f);
  if (z <= 1e-6) return null;
  return [cam.width / 2 + (k * dot(d, right)) / z, cam.height / 2 - (k * dot(d, up)) / z];
}

/**
 * Yaw and pitch (roll and FOV kept) that put the world direction `d` under pixel (x, y): "grab the scene".
 * Gauss-Newton on the pixel error; converges in a few steps for any drag that stays in front of the camera.
 */
export function grabYawPitch(cam0, d, x, y) {
  const cam = { ...cam0 };
  for (let it = 0; it < 8; it++) {
    const p = pixelOf(cam, d);
    if (!p) break;
    const ex = x - p[0], ey = y - p[1];
    if (Math.hypot(ex, ey) < 0.01) break;
    const h = 0.05;
    const py = pixelOf({ ...cam, yaw: cam.yaw + h }, d), pp = pixelOf({ ...cam, pitch: cam.pitch + h }, d);
    if (!py || !pp) break;
    const a = (py[0] - p[0]) / h, c = (py[1] - p[1]) / h, b = (pp[0] - p[0]) / h, e = (pp[1] - p[1]) / h;
    const det = a * e - b * c;
    if (Math.abs(det) < 1e-9) break;
    cam.yaw += (e * ex - b * ey) / det;
    cam.pitch += (-c * ex + a * ey) / det;
    cam.pitch = clamp(cam.pitch, -89.9, 89.9);
  }
  return { yaw: wrap360(cam.yaw), pitch: cam.pitch };
}

/** Move the camera `right` and `forward` metres on the horizontal plane (forward = along the heading). */
export function moveCamera(cam, right, forward) {
  let [lon, lat] = [cam.lon, cam.lat];
  if (forward) [lon, lat] = destination(lon, lat, cam.yaw, forward);
  if (right) [lon, lat] = destination(lon, lat, cam.yaw + 90, right);
  return { lon, lat };
}

/** Flat-earth east/north metre offset from a base position; the inverse of `enOffset`. */
export function offsetEN(lon, lat, e, n) {
  const k = R_EARTH * DEG;
  return [lon + e / (k * Math.cos(lat * DEG)), lat + n / k];
}
export function enOffset(lon0, lat0, lon, lat) {
  const k = R_EARTH * DEG;
  return [(lon - lon0) * k * Math.cos(lat0 * DEG), (lat - lat0) * k];
}

/** Zoom the field of view by `factor` (>1 zooms in) in tan space, so the image scales by `factor`. */
export function zoomFov(hfov, factor, lo = 5, hi = 120) {
  const t = Math.tan((hfov * DEG) / 2) / factor;
  return clamp((2 * Math.atan(t)) / DEG, lo, hi);
}

// ---------- gestures ----------
/**
 * Attaches pointer / wheel / keyboard handlers to `el` (the photo overlay).
 * opts: {
 *   deadZone?(): bool (ignore the first 4 px of a drag), getCamera(): Camera|null, setCamera(cam, final), isActive(): bool, size(): {W, H} working image size,
 *   mode(): 'look'|'move', keyTarget: element that takes keyboard focus, keys: false to leave keyboard handling
 *   to another instance on the same keyTarget
 * }
 * `setCamera` is called on every pointer event (the page throttles drawing to animation frames).
 */
export class PoseControl {
  constructor(el, opts) {
    this.el = el; this.o = opts;
    this.ptrs = new Map(); this.g = null;
    el.addEventListener('pointerdown', (e) => this.#down(e));
    el.addEventListener('pointermove', (e) => this.#move(e));
    el.addEventListener('pointerup', (e) => this.#up(e));
    el.addEventListener('pointercancel', (e) => this.#up(e));
    el.addEventListener('wheel', (e) => this.#wheel(e), { passive: false });
    const kt = opts.keyTarget || el;
    if (opts.keys !== false) kt.addEventListener('keydown', (e) => this.#key(e));
  }

  #px(e) {
    const r = this.el.getBoundingClientRect(), { W, H } = this.o.size();
    return [((e.clientX - r.left) / r.width) * W, ((e.clientY - r.top) / r.height) * H];
  }
  #scale() { const r = this.el.getBoundingClientRect(), { W } = this.o.size(); return W / r.width; }

  #begin() {
    const cam = this.o.getCamera();
    if (!cam) { this.g = null; return; }
    const pts = [...this.ptrs.values()];
    if (pts.length >= 2) {
      const [a, b] = pts, ang = Math.atan2(b.y - a.y, b.x - a.x);
      this.g = { kind: 'pinch', cam, dist: Math.hypot(b.x - a.x, b.y - a.y), ang };
      return;
    }
    const p = pts[0], e = p.ev;
    const kind = e.shiftKey ? 'roll' : (e.altKey || this.o.mode() === 'move') ? 'move' : 'look';
    const { width: W, height: H } = cam;
    this.g = { kind, cam, p0: [p.px, p.py], cx: p.cx, cy: p.cy, a0: Math.atan2(p.py - H / 2, p.px - W / 2) };
    if (kind === 'look') this.g.d = rayAt(cam, p.px, p.py);
  }

  #down(e) {
    if (!this.o.isActive() || (e.pointerType === 'mouse' && e.button !== 0)) return;
    this.el.setPointerCapture(e.pointerId);
    const [px, py] = this.#px(e);
    this.ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY, cx: e.clientX, cy: e.clientY, px, py, ev: e });
    this.o.keyTarget?.focus?.({ preventScroll: true });
    this.#begin();
    this.moved = false;
  }

  #move(e) {
    const p = this.ptrs.get(e.pointerId);
    if (!p || !this.g) return;
    if (!this.moved && this.o.deadZone?.() && Math.hypot(e.clientX - p.cx, e.clientY - p.cy) < 4) return; // a click while picking must not nudge the pose
    p.x = e.clientX; p.y = e.clientY; [p.px, p.py] = this.#px(e); p.ev = e;
    const g = this.g, cam0 = g.cam;
    let cam = null;
    if (g.kind === 'pinch') {
      const [a, b] = [...this.ptrs.values()];
      if (!b) return;
      const dist = Math.hypot(b.x - a.x, b.y - a.y), ang = Math.atan2(b.y - a.y, b.x - a.x);
      let da = (ang - g.ang) / DEG; da = wrap180(da);
      cam = { ...cam0, hfov_deg: zoomFov(cam0.hfov_deg, dist / Math.max(g.dist, 1)), roll: wrap180(cam0.roll - da) };
    } else if (g.kind === 'look') {
      cam = { ...cam0, ...grabYawPitch(cam0, g.d, p.px, p.py) };
    } else if (g.kind === 'roll') {
      const { width: W, height: H } = cam0, a = Math.atan2(p.py - H / 2, p.px - W / 2);
      cam = { ...cam0, roll: wrap180(cam0.roll - wrap180((a - g.a0) / DEG)) };
    } else {
      const k = (e.shiftKey ? 0.1 : 1) * this.#scale(); // metres per screen px (working px scaled)
      const dx = e.clientX - g.cx, dy = e.clientY - g.cy;
      cam = { ...cam0, ...moveCamera(cam0, -dx * k, dy * k) };
    }
    this.moved = true;
    this.o.setCamera(cam, false);
  }

  #up(e) {
    if (!this.ptrs.delete(e.pointerId)) return;
    if (this.moved) this.o.setCamera(this.o.getCamera(), true);
    if (this.ptrs.size) {
      // One finger of a pinch lifted: continue as a look drag from the current pose.
      const p = [...this.ptrs.values()][0]; p.cx = p.x; p.cy = p.y;
      this.#begin();
    } else this.g = null;
    this.moved = false;
  }

  #wheel(e) {
    if (!this.o.isActive()) return;
    const cam = this.o.getCamera();
    if (!cam) return;
    e.preventDefault();
    const dy = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY;
    const factor = Math.exp(-clamp(dy, -200, 200) * 0.0015);
    this.o.setCamera({ ...cam, hfov_deg: zoomFov(cam.hfov_deg, factor) }, true);
  }

  #key(e) {
    if (!this.o.isActive() || e.ctrlKey || e.metaKey) return;
    const cam = this.o.getCamera();
    if (!cam) return;
    const fine = e.shiftKey, ang = fine ? 0.05 : 0.5, step = fine ? 0.2 : 2;
    let n = null;
    const arrow = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (arrow && e.altKey) {
      n = { ...cam, ...moveCamera(cam, arrow[0] * step, arrow[1] * step) };
    } else if (arrow) {
      n = { ...cam, yaw: wrap360(cam.yaw + arrow[0] * ang), pitch: clamp(cam.pitch + arrow[1] * ang, -89.9, 89.9) };
    } else if (e.key === 'q' || e.key === 'Q') n = { ...cam, roll: wrap180(cam.roll - ang) };
    else if (e.key === 'e' || e.key === 'E') n = { ...cam, roll: wrap180(cam.roll + ang) };
    else if (e.key === 'PageUp') n = { ...cam, alt: cam.alt + step };
    else if (e.key === 'PageDown') n = { ...cam, alt: cam.alt - step };
    else if (e.key === '+' || e.key === '=') n = { ...cam, hfov_deg: zoomFov(cam.hfov_deg, fine ? 1.005 : 1.05) };
    else if (e.key === '-' || e.key === '_') n = { ...cam, hfov_deg: zoomFov(cam.hfov_deg, fine ? 1 / 1.005 : 1 / 1.05) };
    if (!n) return;
    e.preventDefault();
    this.o.setCamera(n, true);
  }
}
