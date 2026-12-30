// Draws the placeholder app icon (a ridge, contour lines and the crosshair) as a 1024 px PNG without transparency.
//   node app/tools/make-icon.mjs
import { deflateSync, crc32 } from 'node:zlib';
import { writeFileSync, mkdirSync } from 'node:fs';
const N = 1024, S = 3, dir = new URL('../ios/Resources/Assets.xcassets/', import.meta.url);
const hex = (h) => [1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16));
const sky = hex('#dfe8ea'), far = hex('#8fa79b'), near = hex('#2f4a3d'), line = hex('#5f7f70'), red = hex('#b83a20'), white = hex('#ffffff');
const along = (pts, x) => { for (let i = 1; i < pts.length; i++) if (x <= pts[i][0]) { const [a, b] = [pts[i - 1], pts[i]]; return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]); } return pts.at(-1)[1]; };
const back = [[0, 640], [190, 470], [300, 540], [512, 300], [690, 500], [800, 430], [1024, 620]];
const front = [[0, 800], [260, 640], [430, 730], [700, 590], [1024, 780]];
const cross = (x, y, half) => { const dx = Math.abs(x - 512), dy = Math.abs(y - 300), arm = (a, b) => a <= half && b >= 60 - (half - 13) && b <= 180 + (half - 13); return Math.hypot(dx, dy) <= half + 9 || arm(dx, dy) || arm(dy, dx); };
const at = (x, y) => {
  if (cross(x, y, 13)) return red; if (cross(x, y, 24)) return white;
  const f = y - along(front, x); if (f >= 0) return [70, 150, 240].some((d) => Math.abs(f - d) < 6) ? line : near;
  return y >= along(back, x) ? far : sky;
};
const rows = Buffer.alloc(N * (N * 3 + 1));
for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
  const sum = [0, 0, 0];
  for (let j = 0; j < S; j++) for (let i = 0; i < S; i++) at(x + (i + 0.5) / S, y + (j + 0.5) / S).forEach((v, k) => { sum[k] += v; });
  sum.forEach((v, k) => { rows[y * (N * 3 + 1) + 1 + x * 3 + k] = Math.round(v / (S * S)); });
}
const chunk = (type, data) => { const body = Buffer.concat([Buffer.from(type), data]), out = Buffer.alloc(body.length + 8); out.writeUInt32BE(data.length); body.copy(out, 4); out.writeUInt32BE(crc32(body), body.length + 4); return out; };
const head = Buffer.alloc(13); head.writeUInt32BE(N, 0); head.writeUInt32BE(N, 4); head.set([8, 2, 0, 0, 0], 8);
mkdirSync(new URL('AppIcon.appiconset/', dir), { recursive: true });
const info = { author: 'xcode', version: 1 }, json = (p, v) => writeFileSync(new URL(p, dir), JSON.stringify(v, null, 2) + '\n');
json('Contents.json', { info });
json('AppIcon.appiconset/Contents.json', { images: [{ filename: 'icon.png', idiom: 'universal', platform: 'ios', size: '1024x1024' }], info });
writeFileSync(new URL('AppIcon.appiconset/icon.png', dir), Buffer.concat([Buffer.from('89504e470d0a1a0a', 'hex'), chunk('IHDR', head), chunk('IDAT', deflateSync(rows)), chunk('IEND', Buffer.alloc(0))]));
