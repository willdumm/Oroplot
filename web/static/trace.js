// Drawing a line over the photo, for every tool that needs one (the skyline, a ridge): freehand while the button is
// held, or as straight segments between clicks.

const SAME_SPOT = 10; // CSS px within which the second click of a double-click repeats the last point

export class TraceTool {
  #o; #segments = false;
  /** The line so far, [[x, y], …] in working-image px, or null. */
  pts = null;
  /** Where the next segment would end, while the mouse is over the photo. */
  tip = null;

  /**
   * opts: { active(): bool, toWork(e): [x, y, CSS px per working px], size(): {W, H}, onChange(pointsChanged), onFinish(pts) }.
   * A click that makes `active` true must not also start a line: create the tool before adding such a click handler.
   */
  constructor(el, opts) {
    this.#o = opts;
    el.addEventListener('pointerdown', (e) => {
      if (this.#segments || !opts.active()) return;
      el.setPointerCapture(e.pointerId);
      this.pts = [this.#at(e)]; opts.onChange(true);
    });
    el.addEventListener('pointermove', (e) => {
      if (!this.pts || !opts.active()) return;
      if (!this.#segments) this.pts.push(this.#at(e));
      else if (e.pointerType !== 'touch') this.tip = this.#inFrame(e);
      opts.onChange(false);
    });
    el.addEventListener('pointerup', () => { if (!this.#segments) this.finish(); });
    el.addEventListener('pointerleave', () => { this.tip = null; opts.onChange(false); });
    el.addEventListener('click', (e) => {
      if (!this.#segments || !opts.active()) return;
      if (e.detail > 1 && (!this.pts || this.#repeats(e))) return;
      (this.pts ??= []).push(this.#inFrame(e)); this.tip = null; opts.onChange(true);
    });
    el.addEventListener('dblclick', (e) => {
      if (!this.#segments || !opts.active()) return;
      e.stopPropagation(); // no view zoom
      if (this.pts && this.#repeats(e)) this.finish();
    });
  }

  /** Straight segments between clicks (true) or freehand. Changing it drops an unfinished line. */
  get segments() { return this.#segments; }
  set segments(on) { this.#segments = on; this.clear(); }
  /** Whether a press and drag draws; otherwise it is free to move the view. */
  get claimsDrag() { return !this.#segments && this.#o.active(); }
  get canFinish() { return this.#segments && this.pts?.length > 1; }

  finish() {
    if (!this.pts || (this.#segments && !this.canFinish)) return;
    const pts = this.pts;
    this.clear(); this.#o.onFinish(pts);
  }
  undo() {
    if (!this.#segments || !this.pts) return;
    this.pts.pop(); if (!this.pts.length) this.pts = this.tip = null;
    this.#o.onChange(true);
  }
  clear() { this.pts = this.tip = null; this.#o.onChange(true); }
  /** A second finger came down to move the view: a freehand line ends there, clicked points stay. */
  interrupt() { if (!this.#segments) this.clear(); }

  #at(e) { const [x, y] = this.#o.toWork(e); return [x, y]; }
  /** Clicks beside the photo count at its edge, so that a line can reach it. */
  #inFrame(e) {
    const [x, y] = this.#at(e), { W, H } = this.#o.size();
    return [Math.min(Math.max(x, 0), W), Math.min(Math.max(y, 0), H)];
  }
  #repeats(e) {
    const [x, y] = this.#inFrame(e), [x0, y0] = this.pts.at(-1);
    return Math.hypot(x - x0, y - y0) * this.#o.toWork(e)[2] < SAME_SPOT;
  }
}
