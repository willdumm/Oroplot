// Project COLMAP points with R(q) X + t, pinhole + SIMPLE_RADIAL, and compare with their observations.
import fs from 'fs';
const dir = process.argv[2];
const L = f => fs.readFileSync(`${dir}/${f}`, 'utf8').split('\n').filter(l => l && !l.startsWith('#'));
const cam = L('cameras.txt')[0].split(' ').map(Number); const [f, cx, cy, k] = cam.slice(4);
const il = L('images.txt'); const imgs = {};
for (let i = 0; i < il.length; i += 2) { const t = il[i].split(' '); if (t.length < 10) { i--; continue; } const xy = (il[i + 1] || '').split(' ').map(Number); imgs[t[0]] = { q: t.slice(1, 5).map(Number), t: t.slice(5, 8).map(Number), xy }; }
const R = ([w, x, y, z]) => [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
let n = 0, err = 0;
for (const l of L('points3D.txt').slice(0, 300)) {
  const t = l.split(' ').map(Number); const X = t.slice(1, 4);
  const [iid, idx] = [t[8], t[9]]; const im = imgs[iid]; if (!im) continue;
  const r = R(im.q); const c = [0, 1, 2].map(i => r[i][0] * X[0] + r[i][1] * X[1] + r[i][2] * X[2] + im.t[i]);
  const u = c[0] / c[2], v = c[1] / c[2], d = 1 + k * (u * u + v * v);
  const px = [f * u * d + cx, f * v * d + cy], ob = [im.xy[3 * idx], im.xy[3 * idx + 1]];
  err += Math.hypot(px[0] - ob[0], px[1] - ob[1]); n++;
}
console.log(`mean projection error over ${n} points: ${(err / n).toFixed(3)} px`);
