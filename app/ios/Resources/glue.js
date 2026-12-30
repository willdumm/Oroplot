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
