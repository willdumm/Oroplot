// The two native panes: gestures, crosshair, loupe, markers. Frame-rate work, so none of it goes through core.js.
const HOLD = 350; // ms a finger must rest before the lens opens; long enough that a slow drag doesn't open it
const TAU = 2 * Math.PI, wrap = (a) => a - TAU * Math.round(a / TAU);
export class Pane {
  /** flip: -1 if the world's y points up (ground), 1 if down (picture). draw(ctx, pane) paints the world. */
  constructor({ flip, view, limits, bounds, draw, host }) {
    Object.assign(this, { flip, home: view, view: { ...view, c: [...view.c] }, limits, bounds, draw, host });
    this.canvas = document.createElement('canvas'); this.canvas.tabIndex = 0; this.canvas.setAttribute('role', 'application');
    this.canvas.setAttribute('aria-label', 'Drag to move, pinch to zoom. Arrow keys move, plus and minus zoom, Enter adds the pair.');
    this.ctx = this.canvas.getContext('2d'); this.pt = new Map(); this.size = [1, 1];
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(this.canvas); this.#gestures();
  }
  resize() {
    const r = this.canvas.getBoundingClientRect(); if (!r.width || !r.height) return;
    const d = Math.min(devicePixelRatio || 1, 3); this.size = [r.width, r.height]; this.dpr = d; this.canvas.width = r.width * d; this.canvas.height = r.height * d;
    if (!this.fitted) { this.fitted = true; this.view.s = this.home.span ? Math.max(r.width / this.home.span[0], r.height / this.home.span[1]) : this.view.s; }
    this.paint();
  }
  toScreen([x, y], v = this.view) { const a = Math.cos(v.r) * v.s, b = Math.sin(v.r) * v.s, dx = x - v.c[0], dy = (y - v.c[1]) * this.flip; return [this.size[0] / 2 + a * dx - b * dy, this.size[1] / 2 + b * dx + a * dy]; }
  toWorld([x, y], v = this.view) { const a = Math.cos(v.r) / v.s, b = Math.sin(v.r) / v.s, dx = x - this.size[0] / 2, dy = y - this.size[1] / 2; return [v.c[0] + a * dx + b * dy, v.c[1] + (-b * dx + a * dy) * this.flip]; }
  transform(c, v = this.view) { const a = Math.cos(v.r) * v.s, b = Math.sin(v.r) * v.s, f = this.flip, d = this.dpr, [W, H] = this.size; c.setTransform(d * a, d * b, -d * b * f, d * a * f, d * (W / 2 - a * v.c[0] + b * f * v.c[1]), d * (H / 2 - b * v.c[0] - a * f * v.c[1])); }
  clamp() { const v = this.view; v.s = Math.min(this.limits[1], Math.max(this.limits[0], v.s)); v.c = v.c.map((x, i) => Math.min(this.bounds[1][i], Math.max(this.bounds[0][i], x))); v.r = wrap(v.r); }
  set(v, user) { Object.assign(this.view, v); this.clamp(); this.paint(); if (user) this.host.moved(this); }
  glide(v, user) {
    cancelAnimationFrame(this.af); const a = { ...this.view, c: [...this.view.c] }, t0 = performance.now(), T = matchMedia('(prefers-reduced-motion: reduce)').matches ? 1 : 220;
    const to = { c: a.c, s: a.s, r: a.r, ...v }, dr = wrap(to.r - a.r);
    const step = (t) => { const k = Math.min(1, (t - t0) / T), e = 1 - (1 - k) ** 3; this.set({ c: a.c.map((x, i) => x + (to.c[i] - x) * e), s: a.s * (to.s / a.s) ** e, r: a.r + dr * e }, user); if (k < 1) this.af = requestAnimationFrame(step); };
    this.af = requestAnimationFrame(step);
  }
  zoomAt(p, k, turn = 0) { const w = this.toWorld(p), v = this.view; v.s = Math.min(this.limits[1], Math.max(this.limits[0], v.s * k)); v.r = wrap(v.r + turn); const q = this.toWorld(p); this.set({ c: [v.c[0] + w[0] - q[0], v.c[1] + w[1] - q[1]] }, true); }
  paint() { if (this.queued) return; this.queued = requestAnimationFrame(() => { this.queued = 0; if (this.dpr) this.draw(this.ctx, this); if (this.loupe) this.#paintLoupe(); }); }
  #gestures() {
    const c = this.canvas, at = (e) => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    let start = null, last = null, moved = false, timer = 0, twice = 0;
    c.addEventListener('pointerdown', (e) => {
      try { c.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ }
      cancelAnimationFrame(this.af); const p = at(e); this.pt.set(e.pointerId, p); clearTimeout(timer);
      if (this.pt.size === 1) { start = p; last = p; moved = false; timer = setTimeout(() => { this.loupe = last; this.host.haptic?.(); this.paint(); }, HOLD); }
      else { moved = true; this.#endLoupe(); }
    });
    c.addEventListener('pointermove', (e) => {
      if (!this.pt.has(e.pointerId)) return; const p = at(e), was = this.pt.get(e.pointerId);
      if (this.pt.size === 1) {
        if (!moved && !this.loupe && Math.hypot(p[0] - start[0], p[1] - start[1]) < 7) { last = p; return; }
        if (this.loupe) { this.loupe = p; this.paint(); } else { clearTimeout(timer); moved = true; const a = this.toWorld(was), b = this.toWorld(p); this.set({ c: [this.view.c[0] + a[0] - b[0], this.view.c[1] + a[1] - b[1]] }, true); }
      } else if (this.pt.size === 2) {
        const o = [...this.pt.entries()].find(([id]) => id !== e.pointerId)[1], m0 = [(o[0] + was[0]) / 2, (o[1] + was[1]) / 2], m1 = [(o[0] + p[0]) / 2, (o[1] + p[1]) / 2];
        const d = (q) => [q[0] - o[0], q[1] - o[1]], a = d(was), b = d(p), w = this.toWorld(m0);
        this.view.s = Math.min(this.limits[1], Math.max(this.limits[0], this.view.s * Math.hypot(...b) / Math.max(1, Math.hypot(...a)))); this.view.r += wrap(Math.atan2(b[1], b[0]) - Math.atan2(a[1], a[0]));
        const q = this.toWorld(m1); this.set({ c: [this.view.c[0] + w[0] - q[0], this.view.c[1] + w[1] - q[1]] }, true);
      }
      this.pt.set(e.pointerId, p); last = p;
    });
    const up = (e) => {
      if (!this.pt.delete(e.pointerId)) return; clearTimeout(timer);
      if (this.loupe && e.type === 'pointerup') { const w = this.toWorld(this.loupe); this.#endLoupe(); this.host.picked(this, w); return; }
      this.#endLoupe();
      if (!moved && e.type === 'pointerup' && this.pt.size === 0) {
        const p = at(e), hit = this.host.hit(this, p), now = performance.now();
        if (hit != null) this.host.tapPair(hit); else if (now - twice < 320) { this.glide({ c: this.toWorld(p), s: Math.min(this.limits[1], this.view.s * 2) }, true); twice = 0; }
        else { twice = now; this.glide({ c: this.toWorld(p) }, true); }
      }
    };
    c.addEventListener('pointerup', up); c.addEventListener('pointercancel', up);
    c.addEventListener('contextmenu', (e) => e.preventDefault());
    c.addEventListener('wheel', (e) => { e.preventDefault(); const p = at(e); this.zoomAt(p, Math.exp(-e.deltaY * (e.ctrlKey ? 0.01 : 0.002)), e.shiftKey ? e.deltaX * 0.002 : 0); }, { passive: false });
    c.addEventListener('keydown', (e) => {
      const n = e.shiftKey ? 20 : 2, d = { ArrowLeft: [-n, 0], ArrowRight: [n, 0], ArrowUp: [0, -n], ArrowDown: [0, n] }[e.key], mid = this.size.map((x) => x / 2);
      if (d) this.set({ c: this.toWorld([mid[0] + d[0], mid[1] + d[1]]) }, true); else if (e.key === '+' || e.key === '=') this.zoomAt(mid, 1.25); else if (e.key === '-') this.zoomAt(mid, 0.8); else if (e.key === '[' || e.key === ']') this.zoomAt(mid, 1, e.key === '[' ? -0.05 : 0.05); else if (e.key === 'Enter') this.host.enter(); else return;
      e.preventDefault();
    });
  }
  #endLoupe() { if (this.loupe) { this.loupe = null; this.lens.remove(); this.paint(); } }
  /** A round lens above the finger, showing the picture around it 2.5 times larger. */
  #paintLoupe() {
    const R = 66, Z = 2.5;
    if (!this.lens) { this.lens = document.createElement('canvas'); this.lens.className = 'lens'; this.lens.setAttribute('aria-hidden', 'true'); }
    if (!this.lens.isConnected) document.body.append(this.lens);
    this.lens.width = this.lens.height = 2 * R * this.dpr;
    const real = { view: this.view, size: this.size }, w = this.toWorld(this.loupe);
    this.view = { c: w, s: real.view.s * Z, r: real.view.r }; this.size = [2 * R, 2 * R]; this.inLens = true; this.draw(this.lens.getContext('2d'), this); this.inLens = false; Object.assign(this, real);
    const b = this.canvas.getBoundingClientRect(), x = b.left + this.loupe[0], y = b.top + this.loupe[1], over = y - 2 * R - 44 > 0;
    this.lens.style.cssText = `width:${2 * R}px;height:${2 * R}px;left:${Math.max(4, Math.min(innerWidth - 2 * R - 4, over ? x - R : x < innerWidth / 2 ? x + 50 : x - 50 - 2 * R))}px;top:${over ? y - 2 * R - 44 : Math.max(4, y - R)}px`;
  }
}

export function crosshair(c, pane, color, dim) {
  const [W, H] = pane.size, x = W / 2, y = H / 2, L = pane.inLens ? 40 : 22;
  c.setTransform(pane.dpr, 0, 0, pane.dpr, 0, 0); c.lineCap = 'round'; c.globalAlpha = dim ? 0.45 : 1;
  for (const [col, w] of [['#fff', 4.5], [color, 2]]) { c.strokeStyle = col; c.lineWidth = w; c.beginPath(); for (const [a, b] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { c.moveTo(x + a * 6, y + b * 6); c.lineTo(x + a * L, y + b * L); } c.stroke(); }
  c.fillStyle = '#fff'; c.beginPath(); c.arc(x, y, 2.6, 0, 7); c.fill(); c.fillStyle = color; c.beginPath(); c.arc(x, y, 1.5, 0, 7); c.fill(); c.globalAlpha = 1;
}
/** A numbered pin whose tip is the point, so that the point itself stays visible. */
export function pin(c, pane, world, n, { color, off, ring }) {
  const [x, y] = pane.toScreen(world); c.setTransform(pane.dpr, 0, 0, pane.dpr, 0, 0); c.globalAlpha = off ? 0.5 : 1;
  c.lineWidth = 2; c.strokeStyle = '#fff'; c.fillStyle = color; c.beginPath(); c.moveTo(x, y); c.bezierCurveTo(x - 4, y - 10, x - 11, y - 12, x - 11, y - 22); c.arc(x, y - 22, 11, Math.PI, 0); c.bezierCurveTo(x + 11, y - 12, x + 4, y - 10, x, y); c.closePath(); c.fill(); c.stroke();
  if (ring) { c.strokeStyle = "#ffb020"; c.lineWidth = 3; c.beginPath(); c.arc(x, y - 22, 16, 0, 7); c.stroke(); }
  c.fillStyle = '#fff'; c.font = '700 12px system-ui, sans-serif'; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(n, x, y - 21.5);
  if (off) { c.strokeStyle = '#fff'; c.lineWidth = 2.5; c.beginPath(); c.moveTo(x - 8, y - 14); c.lineTo(x + 8, y - 30); c.stroke(); } c.globalAlpha = 1;
}
