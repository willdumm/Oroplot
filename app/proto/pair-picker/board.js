// A made-up photo of a trail board, drawn from the map data, so that the true match of every pixel is known.
import { invert, jacobian } from './core.js';
export const SIZE = [2400, 1800];
const C = [-60, 260], W = 3700, H = 2500, TURN = -24 * Math.PI / 180; // the board is not north-up
const Q = [[330, 330], [2110, 250], [2190, 1500], [250, 1440]]; // where the board's corners are in the photo

// Homography of the unit square to Q
const [p0, p1, p2, p3] = Q, d1 = [p1[0] - p2[0], p1[1] - p2[1]], d2 = [p3[0] - p2[0], p3[1] - p2[1]], sg = [p0[0] - p1[0] + p2[0] - p3[0], p0[1] - p1[1] + p2[1] - p3[1]];
const D = d1[0] * d2[1] - d2[0] * d1[1], g = (sg[0] * d2[1] - d2[0] * sg[1]) / D, h = (d1[0] * sg[1] - sg[0] * d1[1]) / D;
const HM = [p1[0] - p0[0] + g * p1[0], p3[0] - p0[0] + h * p3[0], p0[0], p1[1] - p0[1] + g * p1[1], p3[1] - p0[1] + h * p3[1], p0[1]];
/** Board coordinates (0..1, y down) to photo pixels, with slight lens distortion. */
const quad = ([u, v]) => {
  const w = g * u + h * v + 1, x = (HM[0] * u + HM[1] * v + HM[2]) / w - 1200, y = (HM[3] * u + HM[4] * v + HM[5]) / w - 900;
  const k = 1 - 0.018 * (x * x + y * y) / 1.5e6; return [x * k + 1200, y * k + 900];
};
/** Ground metres to board coordinates; the illustrator was up to about 25 m off. */
const onBoard = ([x, y]) => {
  const a = x + 22 * Math.sin(y / 620) - C[0], b = y + 18 * Math.sin(x / 540) - C[1], c = Math.cos(TURN), s = Math.sin(TURN);
  return [0.5 + (a * c - b * s) / W, 0.5 - (a * s + b * c) / H];
};
export const truePixel = (m) => quad(onBoard(m));
export const trueGround = (px) => { // Newton in ground space
  const r = invert((q) => truePixel(q), px, C); return r;
};

export function drawBoard(data) {
  const cv = document.createElement('canvas'); [cv.width, cv.height] = SIZE;
  const c = cv.getContext('2d');
  // Behind the board: sky, ridge, firs, gravel
  let gr = c.createLinearGradient(0, 0, 0, 900); gr.addColorStop(0, '#8fb4cf'); gr.addColorStop(1, '#dfe6e0'); c.fillStyle = gr; c.fillRect(0, 0, 2400, 1800);
  c.fillStyle = '#c9d3d8'; c.beginPath(); c.moveTo(0, 420); c.bezierCurveTo(300, 330, 480, 60, 760, 90); c.bezierCurveTo(1010, 80, 1200, 340, 1600, 300); c.lineTo(2400, 380); c.lineTo(2400, 1000); c.lineTo(0, 1000); c.fill();
  let r = 7; const rnd = () => (r = (r * 16807) % 2147483647) / 2147483647;
  for (const [n, col, y, s] of [[70, '#6f8a7d', 640, 0.8], [46, '#3f5c4c', 860, 1.2]]) for (let i = 0; i < n; i++) {
    const x = rnd() * 2500 - 50, t = (180 + rnd() * 220) * s, w = t * 0.2; c.fillStyle = col; c.beginPath(); c.moveTo(x, y - t); c.quadraticCurveTo(x + w * 0.4, y - t * 0.3, x + w, y + 60); c.lineTo(x - w, y + 60); c.quadraticCurveTo(x - w * 0.4, y - t * 0.3, x, y - t); c.fill();
  }
  c.fillStyle = '#4c6353'; c.fillRect(0, 850, 2400, 600); gr = c.createLinearGradient(0, 1300, 0, 1800); gr.addColorStop(0, '#8b8372'); gr.addColorStop(1, '#a89f8b'); c.fillStyle = gr; c.fillRect(0, 1380, 2400, 420);
  const poly = (pts, f = quad) => { c.beginPath(); pts.forEach((p, i) => c[i ? 'lineTo' : 'moveTo'](...f(p))); };
  const edge = (a, b, n = 24) => Array.from({ length: n + 1 }, (_, i) => [a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n]);
  const rect = (x0, y0, x1, y1) => [...edge([x0, y0], [x1, y0]), ...edge([x1, y0], [x1, y1]), ...edge([x1, y1], [x0, y1]), ...edge([x0, y1], [x0, y0])];
  for (const x of [0.12, 0.88]) { poly([[x - 0.022, 0.9], [x + 0.022, 0.9], [x + 0.022, 1.4], [x - 0.022, 1.4]]); c.fillStyle = '#54402e'; c.fill(); poly([[x + 0.006, 0.9], [x + 0.022, 0.9], [x + 0.022, 1.4], [x + 0.006, 1.4]]); c.fillStyle = '#3d2e21'; c.fill(); }
  c.save(); c.shadowColor = 'rgba(0,0,0,.45)'; c.shadowBlur = 40; c.shadowOffsetY = 24; poly(rect(-0.035, -0.15, 1.035, 1.05)); c.fillStyle = '#6a5138'; c.fill(); c.restore();
  poly(rect(-0.035, -0.15, 1.035, -0.135)); c.fillStyle = '#8d6f50'; c.fill();
  poly(rect(0, -0.115, 1, 0)); c.fillStyle = '#161714'; c.fill();
  // The printed map
  c.save(); poly(rect(0, 0, 1, 1)); c.fillStyle = '#d6dcb4'; c.fill(); c.clip();
  const path = (l, close) => { c.beginPath(); for (let i = 0; i < l.length; i += 2) c[i ? 'lineTo' : 'moveTo'](...truePixel([l[i], l[i + 1]])); if (close) c.closePath(); };
  const stroke = (l, col, w, dash = []) => { path(l); c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.lineJoin = c.lineCap = 'round'; c.stroke(); };
  for (const l of data.glacier) { path(l, true); c.fillStyle = '#f3f8f8'; c.fill(); }
  for (const k of data.contours) if (k.e % 200 === 0) for (const l of k.l) stroke(l, 'rgba(120,112,70,.38)', 3);
  for (const l of data.water) { path(l, true); c.fillStyle = '#4f8fb0'; c.fill(); }
  for (const s of data.stream) if (s.n) stroke(s.l, '#4f8fb0', 5);
  for (const s of data.road) if (!s.m) stroke(s.l, '#7b7a70', 17);
  for (const s of data.road) if (!s.m) stroke(s.l, '#fbfaf2', 11);
  for (const s of data.path) if (s.n) stroke(s.l, /Skyline/.test(s.n) ? '#c8452c' : '#6b4a2c', /Skyline/.test(s.n) ? 9 : 6, /Skyline/.test(s.n) ? [] : [16, 13]);
  for (const l of data.building) { path(l, true); c.fillStyle = '#161714'; c.fill(); c.strokeStyle = '#161714'; c.lineWidth = 3; c.setLineDash([]); c.stroke(); }
  /** Text lying on the board: at ground point m, moved by (dx, dy) board pixels. */
  const text = (uv, s, size, col, o = {}) => {
    const [j, q] = jacobian((p) => quad([uv[0] + p[0] / 1800, uv[1] + p[1] / 1216]), [0, 0]);
    c.save(); c.setTransform(j[0], j[2], j[1], j[3], q[0], q[1]); c.font = `${o.w ?? 700} ${size}px "Helvetica Neue", Arial, sans-serif`; c.textAlign = o.a ?? 'left'; c.textBaseline = 'middle';
    if (o.halo) { c.strokeStyle = o.halo; c.lineWidth = 7; c.lineJoin = 'round'; c.strokeText(s, o.dx ?? 0, o.dy ?? 0); } c.fillStyle = col; c.fillText(s, o.dx ?? 0, o.dy ?? 0); c.restore();
  };
  const seen = new Set();
  for (const p of data.point) {
    if (seen.has(p.n) || /Viewpoint/.test(p.n)) continue; seen.add(p.n);
    const uv = onBoard(p.p); if (uv[0] < 0.02 || uv[0] > 0.9 || uv[1] < 0.03 || uv[1] > 0.97) continue;
    const [x, y] = truePixel(p.p); c.setLineDash([]); c.fillStyle = p.k === 'fall' ? '#28678a' : '#161714';
    if (p.k !== 'place') { c.beginPath(); if (p.k === 'peak') { c.moveTo(x, y - 13); c.lineTo(x + 12, y + 9); c.lineTo(x - 12, y + 9); c.closePath(); } else c.arc(x, y, 9, 0, 7); c.fill(); c.strokeStyle = '#fff'; c.lineWidth = 3; c.stroke(); }
    text(uv, p.n, p.k === 'place' ? 40 : 27, p.k === 'fall' ? '#1f587a' : '#161714', { halo: 'rgba(255,255,255,.75)', dx: p.k === 'place' ? -190 : 18, dy: p.k === 'place' ? 34 : 0 });
  }
  const here = data.here, [hx, hy] = truePixel(here); c.beginPath(); c.arc(hx, hy, 17, 0, 7); c.fillStyle = '#d22f1f'; c.fill(); c.lineWidth = 5; c.strokeStyle = '#fff'; c.stroke();
  text(onBoard(here), 'You are here', 32, '#b3200f', { halo: '#fff', dx: 28, dy: 4, w: 800 });
  const n0 = onBoard([C[0], C[1]]), n1 = onBoard([C[0], C[1] + 100]), a = Math.atan2(n1[0] - n0[0], (n0[1] - n1[1]) * H / W);
  { const [nx, ny] = quad([0.945, 0.12]); c.save(); c.translate(nx, ny); c.rotate(a); c.fillStyle = '#161714'; c.beginPath(); c.moveTo(0, -56); c.lineTo(20, 26); c.lineTo(0, 12); c.lineTo(-20, 26); c.fill(); c.font = '800 34px Arial'; c.textAlign = 'center'; c.fillText('N', 0, -66); c.restore(); }
  c.restore();
  text([0.022, -0.06], 'Paradise Trails', 82, '#fff', { w: 800 });
  text([0.978, -0.06], 'Mount Rainier', 38, '#fff', { a: 'right', w: 500 });
  // Glare
  c.save(); poly(rect(0, 0, 1, 1)); c.clip(); gr = c.createLinearGradient(1300, 200, 1800, 900); gr.addColorStop(0, 'rgba(255,255,255,0)'); gr.addColorStop(0.5, 'rgba(255,255,255,.3)'); gr.addColorStop(1, 'rgba(255,255,255,0)'); c.fillStyle = gr; c.fillRect(0, 0, 2400, 1800); c.restore();
  return cv;
}
