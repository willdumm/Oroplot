// Pair picker: screen logic. Pure: no DOM, no clock, no drawing. To be ported to Rust (app-core + georef);
// the scenario files in app/ui/scenarios/pair-picker are the test of the port.
// Image points are picture pixels (y down). Ground points are local metres (x east, y north).

// ---------- fits: picture -> ground ----------
export const METHODS = [
  { id: 'similarity', min: 2 }, { id: 'affine', min: 3 }, { id: 'projective', min: 4 }, { id: 'spline', min: 6 },
];
const MIN = Object.fromEntries(METHODS.map((m) => [m.id, m.min]));

function solve(A, b) { // Gaussian elimination with partial pivoting; null if singular
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-10) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c] / M[c][c]; if (f) for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
  }
  return M.map((r, i) => r[n] / r[i]);
}
function leastSquares(rows, n) { // rows: [coefficients, value, weight]
  const A = Array.from({ length: n }, () => Array(n).fill(0)), b = Array(n).fill(0);
  for (const [c, v, w] of rows) for (let i = 0; i < n; i++) { b[i] += w * c[i] * v; for (let j = 0; j < n; j++) A[i][j] += w * c[i] * c[j]; }
  return solve(A, b);
}
const U = (r2) => (r2 > 0 ? r2 * Math.log(r2) / 2 : 0);

/** Fits `method` to pairs [{px, m, s}]; returns {forward, inverse} or null. Coordinates are centred and scaled first. */
export function fit(method, pairs) {
  if (pairs.length < MIN[method]) return null;
  const mean = (k, i) => pairs.reduce((a, p) => a + p[k][i], 0) / pairs.length;
  const c = [mean('px', 0), mean('px', 1)], g = [mean('m', 0), mean('m', 1)], S = 1000;
  const inn = (q) => [(q[0] - c[0]) / S, -(q[1] - c[1]) / S], out = (q) => [q[0] * S + g[0], q[1] * S + g[1]];
  const P = pairs.map((p) => ({ a: inn(p.px), b: [(p.m[0] - g[0]) / S, (p.m[1] - g[1]) / S], w: 1 / Math.max(p.s ?? 1, 0.5) ** 2 }));
  let f;
  if (method === 'similarity') {
    const r = leastSquares(P.flatMap(({ a, b, w }) => [[[a[0], -a[1], 1, 0], b[0], w], [[a[1], a[0], 0, 1], b[1], w]]), 4);
    if (!r) return null; f = ([x, y]) => [r[0] * x - r[1] * y + r[2], r[1] * x + r[0] * y + r[3]];
  } else if (method === 'affine') {
    const q = [0, 1].map((k) => leastSquares(P.map(({ a, b, w }) => [[a[0], a[1], 1], b[k], w]), 3));
    if (!q[0] || !q[1]) return null; f = ([x, y]) => q.map((r) => r[0] * x + r[1] * y + r[2]);
  } else if (method === 'projective') {
    let h = null;
    for (let it = 0; it < 4; it++) { // reweighted so that the ground distance, not the algebraic error, is minimised
      const rows = P.flatMap(({ a: [x, y], b: [X, Y], w }) => {
        const d = h ? h[6] * x + h[7] * y + 1 : 1, v = w / (d * d);
        return [[[x, y, 1, 0, 0, 0, -X * x, -X * y], X, v], [[0, 0, 0, x, y, 1, -Y * x, -Y * y], Y, v]];
      });
      h = leastSquares(rows, 8); if (!h) return null;
    }
    if (P.some(({ a }) => h[6] * a[0] + h[7] * a[1] + 1 < 0.05)) return null; // folded: the points contradict a flat picture
    f = ([x, y]) => { const d = h[6] * x + h[7] * y + 1; return [(h[0] * x + h[1] * y + h[2]) / d, (h[3] * x + h[4] * y + h[5]) / d]; };
  } else {
    const n = P.length, A = [], row = (q) => [...P.map(({ a }) => U((a[0] - q[0]) ** 2 + (a[1] - q[1]) ** 2)), 1, q[0], q[1]];
    for (const { a } of P) A.push(row(a));
    for (let k = 0; k < 3; k++) A.push([...P.map(({ a }) => [1, a[0], a[1]][k]), 0, 0, 0]);
    const q = [0, 1].map((k) => solve(A, [...P.map(({ b }) => b[k]), 0, 0, 0]));
    if (!q[0] || !q[1]) return null; f = (p) => { const r = row(p); return q.map((w) => r.reduce((s, v, i) => s + v * w[i], 0)); };
    if (n < MIN.spline) return null;
  }
  const forward = (p) => out(f(inn(p)));
  return { forward, inverse: (m) => invert(forward, m, c) };
}
/** Newton iteration for the picture point that `forward` sends to m. */
export function invert(forward, m, start) {
  let p = [...start];
  for (let i = 0; i < 25; i++) {
    const [j, q] = jacobian(forward, p), e = [m[0] - q[0], m[1] - q[1]], d = j[0] * j[3] - j[1] * j[2];
    if (!Number.isFinite(d) || Math.abs(d) < 1e-9) break;
    const s = [(j[3] * e[0] - j[1] * e[1]) / d, (-j[2] * e[0] + j[0] * e[1]) / d], L = Math.hypot(...s), k = L > 800 ? 800 / L : 1;
    p = [p[0] + s[0] * k, p[1] + s[1] * k];
    if (L < 1e-3) break;
  }
  return p;
}
/** [[dX/dx, dX/dy, dY/dx, dY/dy], value] of f at p. */
export function jacobian(f, p, h = 1) {
  const q = f(p), a = f([p[0] + h, p[1]]), b = f([p[0], p[1] + h]);
  return [[(a[0] - q[0]) / h, (b[0] - q[0]) / h, (a[1] - q[1]) / h, (b[1] - q[1]) / h], q];
}
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const rms = (v) => Math.sqrt(v.reduce((a, x) => a + x * x, 0) / v.length);

/** Per pair: how far the fit to all the other pairs misses it, in metres. Null when too few pairs. */
function leaveOneOut(method, pairs) {
  if (pairs.length <= MIN[method]) return null;
  const e = pairs.map((p, i) => { const f = fit(method, pairs.filter((_, j) => j !== i)); return f ? dist(f.forward(p.px), p.m) : null; });
  return e.some((v) => v == null || !Number.isFinite(v)) ? null : e;
}
function chooseMethod(pairs) {
  const n = pairs.length;
  if (n < 2) return null;
  if (n === 2) return 'similarity';
  if (n === 3) return 'affine';
  const a = leaveOneOut('affine', pairs), p = leaveOneOut('projective', pairs);
  if (n === 4) { // perspective fits any four pairs, so it is only used when a stretch clearly does not
    const span = Math.max(...pairs.map((q) => dist(q.m, pairs[0].m)));
    return a && rms(a) > 0.03 * span ? 'projective' : 'affine';
  }
  return p && (!a || rms(p) < 0.9 * rms(a)) ? 'projective' : 'affine'; // the spline is never chosen silently
}
/** The pair whose removal makes the others agree far better, if there are enough pairs to tell. */
function findOutlier(method, pairs, all) {
  if (!all || pairs.length < MIN[method] + 2) return null;
  let best = null;
  pairs.forEach((p, i) => {
    const e = leaveOneOut(method, pairs.filter((_, j) => j !== i));
    if (e && (!best || rms(e) < best.r)) best = { id: p.id, r: rms(e), e: all[i] };
  });
  const s = pairs.map((p) => p.s ?? 1).sort((a, b) => a - b)[pairs.length >> 1];
  return best && rms(all) > 2.5 * best.r && best.e > 5 * s ? best.id : null;
}
const PARAMS = { similarity: 4, affine: 6, projective: 8 };
/**
 * The pair that fits worst, if chance would rarely make one so bad: an outlier test on each left-out pair (F with 2
 * and dof degrees of freedom, times the number of pairs), so an edge pair is not blamed for being at the edge.
 */
function findSuspect(f, pairs) {
  const dof = 2 * (pairs.length - 1) - PARAMS[f.method];
  if (!(dof > 0)) return null; // also the spline, which goes through every pair
  const miss = (g, p) => { const q = g.forward(p.px); return [q[0] - p.m[0], q[1] - p.m[1]]; };
  const floor = pairs.map((p) => p.s ?? 1).sort((a, b) => a - b)[pairs.length >> 1] ** 2; // nobody picks better than this
  let best = null;
  pairs.forEach((p, i) => {
    const rest = pairs.filter((_, j) => j !== i), g = fit(f.method, rest); if (!g) return;
    const e = miss(g, p), r = miss(f, p), s2 = Math.max(floor, rest.reduce((a, q) => { const d = miss(g, q); return a + d[0] ** 2 + d[1] ** 2; }, 0) / dof);
    const F = Math.max(0, e[0] * r[0] + e[1] * r[1]) / 2 / s2, chance = pairs.length * (1 + 2 * F / dof) ** (-dof / 2);
    if (!best || chance < best.chance) best = { p, chance };
  });
  return best && best.chance < 0.05 && !best.p.seen ? best.p.id : null;
}
function hullShare(pts, [w, h]) { // area of the points' convex hull over the picture's
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]), x = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const half = (l) => l.reduce((r, q) => { while (r.length > 1 && x(r.at(-2), r.at(-1), q) <= 0) r.pop(); r.push(q); return r; }, []);
  const c = [...half(p).slice(0, -1), ...half(p.reverse()).slice(0, -1)];
  return Math.abs(c.reduce((a, q, i) => { const n = c[(i + 1) % c.length]; return a + q[0] * n[1] - n[0] * q[1]; }, 0)) / 2 / (w * h);
}

// ---------- state ----------
export const initial = (size) => ({ size, pairs: [], pending: { px: null, m: null }, selected: null, method: 'auto', nextId: 1, accepted: false, past: [], future: [] });
const KEEP = ['pairs', 'method', 'nextId'];
const saved = (s) => Object.fromEntries(KEEP.map((k) => [k, s[k]]));
const change = (s, patch) => ({ ...s, ...patch, past: [...s.past, saved(s)].slice(-50), future: [], accepted: false });
const NONE = { px: null, m: null };

/** Applies one event. Unknown or impossible events leave the state as it is. */
export function handle(s, e) {
  const has = s.pairs.some((p) => p.id === e.id);
  switch (e.type) {
    case 'add': // both sides at once: what is under the two crosshairs
      return change(s, { pairs: [...s.pairs, { id: s.nextId, px: e.px, m: e.m, s: e.s, src: e.src ?? 'map', off: false }], nextId: s.nextId + 1, pending: NONE, selected: null });
    case 'pickImage': case 'pickGround': { // one side at a time (press and hold)
      if (s.selected != null) { // corrects that side of the selected pair
        const side = e.type === 'pickImage' ? { px: e.px } : { m: e.m, src: e.src ?? 'map' };
        return change(s, { pairs: s.pairs.map((p) => (p.id === s.selected ? { ...p, ...side, s: Math.max(p.s ?? 0, e.s ?? 0), seen: false } : p)), selected: null });
      }
      const pending = e.type === 'pickImage' ? { ...s.pending, px: e.px } : { ...s.pending, m: e.m, src: e.src };
      pending.s = Math.hypot(s.pending.s ?? 0, e.s ?? 0);
      return pending.px && pending.m ? handle(s, { type: 'add', ...pending }) : { ...s, pending, selected: null };
    }
    case 'clearPending': return { ...s, pending: NONE };
    case 'select': return { ...s, pairs: s.pairs.map((p) => (p.id === e.id ? { ...p, seen: true } : p)), selected: has && e.id !== s.selected ? e.id : null, pending: NONE };
    case 'move': return has ? change(s, { pairs: s.pairs.map((p) => (p.id === e.id ? { ...p, px: e.px, m: e.m, s: e.s, src: e.src ?? 'map', seen: false } : p)), selected: null }) : s;
    case 'toggle': return has ? change(s, { pairs: s.pairs.map((p) => (p.id === e.id ? { ...p, off: !p.off } : p)) }) : s;
    case 'delete': return has ? change(s, { pairs: s.pairs.filter((p) => p.id !== e.id), selected: null }) : s;
    case 'method': return change(s, { method: e.method });
    case 'undo': if (s.pending.px || s.pending.m) return { ...s, pending: NONE }; // the half-made pair goes first
      return s.past.length ? { ...s, ...s.past.at(-1), past: s.past.slice(0, -1), future: [saved(s), ...s.future], selected: null, pending: NONE, accepted: false } : s;
    case 'redo': return s.future.length ? { ...s, ...s.future[0], future: s.future.slice(1), past: [...s.past, saved(s)], selected: null, pending: NONE, accepted: false } : s;
    case 'accept': return view(s).can.accept ? { ...s, accepted: true, selected: null } : s;
    default: return s;
  }
}

/** The fit in use, for drawing and for moving one side with the other. */
export function currentFit(s) {
  const on = s.pairs.filter((p) => !p.off);
  let method = s.method === 'auto' ? chooseMethod(on) : s.method;
  let f = method && fit(method, on);
  if (!f && s.method !== 'auto') { method = chooseMethod(on); f = method && fit(method, on); }
  return f ? { ...f, method, on } : null;
}

/** Everything the screen shows, as plain data. */
export function view(s) {
  const f = currentFit(s), on = s.pairs.filter((p) => !p.off), n = on.length;
  const loo = f && leaveOneOut(f.method, on), bad = f && findOutlier(f.method, on, loo), suspect = f && !bad ? findSuspect(f, on) : null;
  const error = loo && rms(loo), diag = f && dist(f.forward([0, 0]), f.forward(s.size));
  const verdict = !f ? 'none' : !loo ? 'unchecked' : bad ? 'conflict' : error <= 0.008 * diag ? 'good' : error <= 0.025 * diag ? 'fair' : 'poor';
  const sel = s.pairs.find((p) => p.id === s.selected);
  const no = (id) => s.pairs.findIndex((p) => p.id === id) + 1;
  const flexible = n >= 8 && f && f.method !== 'spline' && loo && !bad ? leaveOneOut('spline', on) : null;
  const prompt = s.pending.px ? { key: 'now_ground' } : s.pending.m ? { key: 'now_image' }
    : sel ? { key: 'selected', n: no(sel.id) }
    : n === 0 ? { key: 'start' } : n === 1 ? { key: 'second' } : n === 2 ? { key: 'third' }
    : !f ? { key: 'in_line' }
    : bad ? { key: 'conflict', n: no(bad) }
    : suspect ? { key: 'suspect', n: no(suspect) } // gentle: goes away once the pair has been looked at
    : verdict === 'unchecked' ? { key: 'check' }
    : hullShare(on.map((p) => p.px), s.size) < 0.06 ? { key: 'spread' }
    : verdict === 'poor' ? { key: 'poor' }
    : flexible && rms(flexible) < 0.6 * error ? { key: 'flexible' }
    : verdict === 'fair' ? { key: 'fair' } : { key: 'good' };
  prompt.tone = prompt.key === 'conflict' ? 'warn' : prompt.key === 'good' ? 'good' : 'plain';
  return {
    pairs: s.pairs.map((p) => ({
      id: p.id, n: no(p.id), px: p.px, m: p.m, src: p.src, off: p.off, selected: p.id === s.selected, flagged: p.id === bad,
      error_m: loo && !p.off ? loo[on.indexOf(p)] : null,
    })),
    pending: s.pending, prompt,
    verdict, method: s.method,
    fit: f && { method: f.method, error_m: error },
    methods: [{ id: 'auto', enabled: true, need: 0 }, ...METHODS.map((m) => ({ id: m.id, enabled: n >= m.min, need: Math.max(0, m.min - n) }))],
    primary: sel ? { key: 'move', n: no(sel.id) } : { key: 'add', n: s.pairs.length + 1 },
    can: { undo: s.past.length > 0 || !!s.pending.px || !!s.pending.m, redo: s.future.length > 0, accept: !!f && n >= 3, preview: !!f && n >= 3, link: !!f },
    accepted: s.accepted,
  };
}
