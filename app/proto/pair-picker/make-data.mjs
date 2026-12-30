// Builds data.json for the prototype: OSM features and contours around Paradise, Mount Rainier.
// Usage: node make-data.mjs <osm.json from Overpass> <dir of z13 Terrarium PNGs named x-y.png> <out.json>
// (d3-contour must be installed where this is run: D3=<path to d3-contour.mjs>)
import { readFileSync, writeFileSync } from 'node:fs';
import { inflateSync } from 'node:zlib';
import { pathToFileURL } from 'node:url';
const { contours } = await import(pathToFileURL(process.env.D3).href);
const [,, osmFile, tileDir, out] = process.argv;

const LAT0 = 46.7945, LON0 = -121.7325, R = 6378137, RAD = Math.PI / 180, K = Math.cos(LAT0 * RAD);
const merc = (lat) => Math.log(Math.tan(Math.PI / 4 + lat * RAD / 2));
const Y0 = merc(LAT0);
/** Local metres: Web Mercator scaled to be true at the centre, x east, y north. */
const local = (lon, lat) => [(lon - LON0) * RAD * R * K, (merc(lat) - Y0) * R * K];
const HALF = [2700, 2300];

function png(buf) {
  let p = 8, w, h, bpp; const parts = [];
  while (p < buf.length) {
    const n = buf.readUInt32BE(p), t = buf.toString('latin1', p + 4, p + 8), d = buf.subarray(p + 8, p + 8 + n);
    if (t === 'IHDR') { w = d.readUInt32BE(0); h = d.readUInt32BE(4); bpp = { 2: 3, 6: 4 }[d[9]]; if (d[8] !== 8 || !bpp) throw new Error('PNG type'); }
    if (t === 'IDAT') parts.push(d);
    p += 12 + n;
  }
  const raw = inflateSync(Buffer.concat(parts)), s = w * bpp, o = Buffer.alloc(s * h);
  for (let y = 0; y < h; y++) for (let i = 0; i < s; i++) {
    const f = raw[y * (s + 1)], v = raw[y * (s + 1) + 1 + i];
    const a = i >= bpp ? o[y * s + i - bpp] : 0, b = y ? o[(y - 1) * s + i] : 0, c = i >= bpp && y ? o[(y - 1) * s + i - bpp] : 0;
    const q = a + b - c, pa = Math.abs(q - a), pb = Math.abs(q - b), pc = Math.abs(q - c);
    o[y * s + i] = v + [0, a, b, (a + b) >> 1, pa <= pb && pa <= pc ? a : pb <= pc ? b : c][f];
  }
  return { w, h, at: (x, y) => { const i = y * s + x * bpp; return o[i] * 256 + o[i + 1] + o[i + 2] / 256 - 32768; } };
}
const [X, Y] = [[1325, 1326], [2887, 2888]], N = 512, grid = new Float64Array(N * N);
X.forEach((tx, i) => Y.forEach((ty, j) => {
  const t = png(readFileSync(`${tileDir}/${tx}-${ty}.png`));
  for (let y = 0; y < 256; y++) for (let x = 0; x < 256; x++) grid[(y + j * 256) * N + x + i * 256] = t.at(x, y);
}));
const world = 256 * 2 ** 13;
const fromGrid = ([gx, gy]) => {
  const lon = (X[0] * 256 + gx) / world * 360 - 180, m = Math.PI * (1 - 2 * (Y[0] * 256 + gy) / world);
  return local(lon, Math.atan(Math.sinh(m)) / RAD);
};

const inside = ([x, y]) => Math.abs(x) <= HALF[0] && Math.abs(y) <= HALF[1];
/** Pieces of a line inside the map box (cut at vertices; the box edge is hidden by the page). */
function clip(l) {
  const r = []; let c = [];
  l.forEach((p, i) => { if (inside(p) || (l[i - 1] && inside(l[i - 1])) || (l[i + 1] && inside(l[i + 1]))) c.push(p); else { if (c.length > 1) r.push(c); c = []; } });
  if (c.length > 1) r.push(c);
  return r;
}
/** Joins ways end to end into closed rings. */
function rings(parts) {
  const near = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) < 0.5, left = parts.map((p) => [...p]), out = [];
  while (left.length) {
    let r = left.shift();
    for (let i = 0; !near(r[0], r.at(-1)) && i < left.length; i++) {
      const q = left[i], d = near(r.at(-1), q[0]) ? q : near(r.at(-1), q.at(-1)) ? [...q].reverse() : null;
      if (d) { r = [...r, ...d.slice(1)]; left.splice(i, 1); i = -1; }
    }
    if (near(r[0], r.at(-1))) out.push(r.slice(0, -1));
  }
  return out;
}
/** A ring cut to the map box (Sutherland-Hodgman). */
function clipRing(r) {
  for (const [k, s] of [[0, 1], [0, -1], [1, 1], [1, -1]]) {
    const lim = HALF[k] + 200, inn = (p) => p[k] * s <= lim;
    r = r.flatMap((p, i) => { const q = r.at(i - 1), t = (lim * s - q[k]) / (p[k] - q[k]), x = [q[0] + (p[0] - q[0]) * t, q[1] + (p[1] - q[1]) * t]; return inn(p) ? (inn(q) ? [p] : [x, p]) : inn(q) ? [x] : []; });
  }
  return r;
}
function simplify(l, tol) {
  if (l.length < 3) return l;
  const [a, b] = [l[0], l.at(-1)], dx = b[0] - a[0], dy = b[1] - a[1], d = Math.hypot(dx, dy);
  let m = 0, k = 0;
  for (let i = 1; i < l.length - 1; i++) {
    const e = d < 1e-6 ? Math.hypot(l[i][0] - a[0], l[i][1] - a[1]) : Math.abs((l[i][0] - a[0]) * dy - (l[i][1] - a[1]) * dx) / d;
    if (e > m) { m = e; k = i; }
  }
  return m <= tol ? [a, b] : [...simplify(l.slice(0, k + 1), tol).slice(0, -1), ...simplify(l.slice(k), tol)];
}
const flat = (l) => l.flatMap(([x, y]) => [Math.round(x), Math.round(y)]);

const levels = []; for (let e = 1200; e < 3400; e += 40) levels.push(e);
const cont = contours().size([N, N]).smooth(true).thresholds(levels)(grid).map((c) => ({
  e: c.value,
  l: c.coordinates.flat().flatMap((ring) => clip(ring.filter(([x, y]) => x > 1 && y > 1 && x < N - 1 && y < N - 1).map(fromGrid))).map((l) => flat(simplify(l, 3))).filter((l) => l.length > 8),
})).filter((c) => c.l.length);

const f = { glacier: [], water: [], building: [], stream: [], road: [], path: [], point: [] };
const line = (e) => e.geometry.filter(Boolean).map((p) => local(p.lon, p.lat));
for (const e of JSON.parse(readFileSync(osmFile)).elements) {
  const t = e.tags ?? {};
  if (e.type === 'node') {
    const kind = t.natural === 'peak' ? 'peak' : t.waterway === 'waterfall' ? 'fall' : t.tourism === 'viewpoint' ? 'view' : t.place ? 'place' : null;
    const p = local(e.lon, e.lat);
    if (kind && t.name && inside(p)) f.point.push({ k: kind, n: t.name, p: flat([p]) });
    continue;
  }
  if (t.natural === 'glacier') {
    const parts = (e.type === 'way' ? [e] : e.members.filter((m) => m.geometry && m.role !== 'inner')).map(line);
    for (const r of rings(parts)) { const c = clipRing(r); if (c.length > 2) f.glacier.push(flat(simplify([...c, c[0]], 4))); }
    continue;
  }
  if (e.type !== 'way' || !e.geometry) continue;
  const key = t.building ? 'building' : t.natural === 'water' ? 'water' : t.waterway && t.waterway !== 'dam' ? 'stream'
    : /^(path|footway|steps|pedestrian)$/.test(t.highway) ? 'path' : t.highway ? 'road' : null;
  if (!key) continue;
  if (key === 'building' || key === 'water') { const l = line(e); if (l.some(inside)) f[key].push(flat(simplify(l, 1))); continue; }
  for (const l of clip(line(e))) f[key].push({ n: t.name, m: t.highway === 'service' || t.highway === 'footway' && !t.name ? 1 : undefined, l: flat(simplify(l, 2)) });
}
writeFileSync(out, JSON.stringify({ about: 'Paradise, Mount Rainier. Map data (c) OpenStreetMap contributors, ODbL. Elevation: Terrain Tiles on AWS (USGS 3DEP). Local metres, x east, y north.', origin: [LON0, LAT0], half: HALF, here: [-330, -880], contours: cont, ...f }));
console.log(Object.entries(f).map(([k, v]) => `${k} ${v.length}`).join(', '), `contours ${cont.length} levels`);
