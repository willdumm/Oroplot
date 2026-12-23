// View zoom and pan of a pane (the photo, the terrain): magnifies what is shown, and never touches
// the camera pose. Positions are fractions of the photo frame, so two panes of different sizes can share a view.
import { clamp } from './geo.js';

const MAX_ZOOM = 40;
const CLICK_SLOP = 4; // px a press may move and still be a click

let spaceDown = false;
addEventListener('keydown', (e) => { if (e.code === 'Space') spaceDown = true; });
addEventListener('keyup', (e) => { if (e.code === 'Space') spaceDown = false; });
addEventListener('blur', () => { spaceDown = false; });

/**
 * Gestures on `el` (an element that holds only the pane's canvases): wheel or pinch zooms, drag pans, double-click
 * zooms in or back to fit. A tool that draws with the pointer claims single-pointer drags; space+drag, the middle
 * button and two fingers still move the view then. A press that moved never reaches click handlers.
 * opts: { size(): {W, H}|null working image size, onChange(view, fromUser), claimsDrag(e): bool, cancelTool(),
 *         claimsWheel?(e): bool }
 */
export class PaneView {
  #ptrs = new Map(); #g = null; #moved = false;

  constructor(el, opts) {
    this.el = el; this.o = opts;
    this.z = 1; this.cx = 0.5; this.cy = 0.5;
    const cap = { capture: true };
    el.addEventListener('pointerdown', (e) => this.#down(e), cap);
    el.addEventListener('pointermove', (e) => this.#move(e), cap);
    for (const t of ['pointerup', 'pointercancel']) el.addEventListener(t, (e) => this.#up(e), cap);
    el.addEventListener('click', (e) => { if (this.#moved) e.stopImmediatePropagation(); }, cap);
    el.addEventListener('dblclick', (e) => { if (!this.#moved && !this.o.claimsDrag(e)) this.z > 1 ? this.fit() : this.zoomBy(3, e.clientX, e.clientY); });
    el.addEventListener('wheel', (e) => this.#wheel(e), { passive: false });
    new ResizeObserver(() => { this.#clamp(); this.o.onChange(this, false); }).observe(el);
  }

  /** Where the whole photo frame lies in the pane, in CSS px from the pane's top left; null without a photo or a size. */
  rect() {
    const s = this.o.size(), w = this.el.clientWidth, h = this.el.clientHeight;
    if (!s || !w || !h) return null;
    const k = Math.min(w / s.W, h / s.H) * this.z, width = s.W * k, height = s.H * k;
    return { left: w / 2 - this.cx * width, top: h / 2 - this.cy * height, width, height, k };
  }

  /** Pointer position -> [x, y] in working-image px, and CSS px per working px. */
  toWork(e) {
    const r = this.rect(), b = this.el.getBoundingClientRect();
    return [(e.clientX - b.left - r.left) / r.k, (e.clientY - b.top - r.top) / r.k, r.k];
  }

  set({ z, cx, cy }, fromUser = false) {
    Object.assign(this, { z, cx, cy });
    this.#clamp(); this.o.onChange(this, fromUser);
  }
  fit() { this.set({ z: 1, cx: 0.5, cy: 0.5 }, true); }

  /** Zoom by `f`, keeping the point under (clientX, clientY) in place (default: the pane's centre). */
  zoomBy(f, clientX, clientY) {
    const r = this.rect(); if (!r) return;
    const b = this.el.getBoundingClientRect(), w = b.width, h = b.height;
    const px = clientX == null ? w / 2 : clientX - b.left, py = clientY == null ? h / 2 : clientY - b.top;
    const z = clamp(this.z * f, 1, MAX_ZOOM), q = z / this.z;
    const u = (px - r.left) / r.width, v = (py - r.top) / r.height; // the frame point to keep
    this.set({ z, cx: u + (w / 2 - px) / (r.width * q), cy: v + (h / 2 - py) / (r.height * q) }, true);
  }
  #panBy(dx, dy) {
    const r = this.rect(); if (!r) return;
    this.set({ z: this.z, cx: this.cx - dx / r.width, cy: this.cy - dy / r.height }, true);
  }
  /** An axis the frame does not fill is centred; otherwise the frame has to cover the pane. */
  #clamp() {
    const r = this.rect(); if (!r) return;
    const axis = (c, pane, size) => { const half = pane / size / 2; return half >= 0.5 ? 0.5 : clamp(c, half, 1 - half); };
    this.cx = axis(this.cx, this.el.clientWidth, r.width); this.cy = axis(this.cy, this.el.clientHeight, r.height);
  }

  #down(e) {
    if (!this.o.size()) return;
    if (!this.#ptrs.size) this.#moved = false;
    this.#ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY, x0: e.clientX, y0: e.clientY });
    if (this.#ptrs.size === 2) {
      this.o.cancelTool(); this.#g = 'pinch'; this.#moved = true;
    } else if (this.#ptrs.size === 1) {
      const force = e.button === 1 || (e.button === 0 && spaceDown);
      this.#g = force || (e.button === 0 && !this.o.claimsDrag(e)) ? 'pan' : null;
      if (force) { e.preventDefault(); e.stopPropagation(); }
    }
    if (this.#g) e.target.setPointerCapture?.(e.pointerId);
    if (this.#g === 'pinch' || this.#ptrs.size > 2) e.stopPropagation();
  }
  #move(e) {
    const p = this.#ptrs.get(e.pointerId); if (!p) return;
    if (Math.hypot(e.clientX - p.x0, e.clientY - p.y0) > CLICK_SLOP) this.#moved = true;
    if (!this.#g) return;
    e.stopPropagation();
    const spread = () => {
      const [a, b] = [...this.#ptrs.values()];
      return b ? { d: Math.hypot(a.x - b.x, a.y - b.y), x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 } : null;
    };
    if (this.#g === 'pan') {
      if (!this.#moved) return;
      const dx = e.clientX - p.x, dy = e.clientY - p.y;
      p.x = e.clientX; p.y = e.clientY;
      this.#panBy(dx, dy);
    } else {
      const s0 = spread(); p.x = e.clientX; p.y = e.clientY; const s1 = spread();
      if (!s0 || !s1) return;
      this.#panBy(s1.x - s0.x, s1.y - s0.y);
      this.zoomBy(s1.d / Math.max(s0.d, 1), s1.x, s1.y);
    }
  }
  #up(e) {
    this.#ptrs.delete(e.pointerId);
    if (this.#g !== 'pinch' || !this.#ptrs.size) this.#g = null; // a finger left over from a pinch does nothing
  }
  #wheel(e) {
    if (!this.o.size() || this.o.claimsWheel?.(e)) return;
    e.preventDefault();
    const dy = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY;
    // Trackpad pinches arrive as ctrl+wheel with small deltas.
    this.zoomBy(Math.exp(-clamp(dy, -200, 200) * (e.ctrlKey ? 0.01 : 0.002)), e.clientX, e.clientY);
  }
}
