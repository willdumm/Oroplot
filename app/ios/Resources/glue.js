// Runs core.js (the screen logic) in the app until it is ported to Rust. Pictures: 2400 x 1800.
var S = initial([2400, 1800]), F = null;
function out() { F = currentFit(S); const lines = {}; if (F) for (const p of S.pairs) if (!p.off) lines[p.id] = F.forward(p.px); return JSON.stringify({ view: view(S), state: S, lines }); }
function step(e) { S = handle(S, JSON.parse(e)); return out(); }
function restore(s) { S = JSON.parse(s); return out(); }
function replay(events) { S = JSON.parse(events).reduce(handle, initial([2400, 1800])); return out(); }
function near(px) { const [j, m] = jacobian(F.forward, px); return { m, turn: Math.atan2(j[1] + j[2], j[0] - j[3]), k: Math.hypot(j[1] + j[2], j[0] - j[3]) / 2 }; }
function metresPerPixel(x, y) { return F ? near([x, y]).k : 1.6; }
/** Centre, scale and turn that make the other view show the same place: [x, y, s, r]. */
function toGround(x, y, s, r) { if (!F) return null; const n = near([x, y]); return [n.m[0], n.m[1], s / n.k, r + n.turn]; }
function toPhoto(x, y, s, r) { if (!F) return null; const px = F.inverse([x, y]), n = near(px); return [px[0], px[1], s * n.k, r - n.turn]; }
// The board in the trial photo; the finished app gets it from the crop step.
const BOARD = [[330, 330], [2110, 250], [2190, 1500], [250, 1440]];
/** Matching points for the preview, as [photo x, photo y, ground x, ground y, ...], n + 1 to a row, m + 1 rows. */
function mesh(n, m) {
  if (!F) return null;
  const out = [], [a, b, c, d] = BOARD;
  for (let j = 0; j <= m; j++) for (let i = 0; i <= n; i++) { const u = i / n, v = j / m, px = [0, 1].map((k) => (1 - v) * ((1 - u) * a[k] + u * b[k]) + v * ((1 - u) * d[k] + u * c[k])); out.push(...px, ...F.forward(px)); }
  return out;
}
function boardCentre() { return F ? F.forward([1220, 880]) : null; }
