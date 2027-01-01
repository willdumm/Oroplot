// Makes the gallery's pictures: maps in the app's own style, a landscape "photo" computed from the terrain, and the trail
// board, with everything drawn on them (ridgelines, trail, places) worked out from the same data. No real photo is used.
//   REGION=<dir from make-region.mjs, Mount Rainier> NPM=<node_modules with pmtiles> PLAYWRIGHT=<package.json that has playwright>
//   CHROME=<chromium> SERVE=<tiles example `serve`> node app/proto/gallery/make-pictures.mjs
import { createRequire } from 'node:module'; import http from 'node:http'; import { spawn } from 'node:child_process';
import { open, readFile, stat, writeFile, mkdir } from 'node:fs/promises'; import { extname } from 'node:path';
const { REGION, NPM, PLAYWRIGHT, CHROME, SERVE } = process.env, root = new URL('../../../', import.meta.url).pathname, out = root + 'app/proto/gallery/pictures/';
const { chromium } = createRequire(PLAYWRIGHT)('playwright'), only = process.argv[2];
const srv = spawn(SERVE, [REGION + '/dem.pmtiles']), addr = await new Promise((r) => srv.stdout.once('data', (d) => r(String(d).trim()))); srv.stderr.resume();
const T = { '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.html': 'text/html', '.json': 'application/json' };
const web = http.createServer(async (q, a) => {
  try {
    const p = decodeURIComponent(q.url.split('?')[0]);
    if (p === '/') { a.setHeader('content-type', 'text/html'); return a.end('<!doctype html><link rel=stylesheet href=/v/maplibre-gl.css><style>body,#m{margin:0;height:100vh}.maplibregl-ctrl{display:none!important}</style><div id=m></div><script src=/v/maplibre-gl.js></script><script src=/npm/pmtiles/dist/pmtiles.js></script>'); }
    if (p.startsWith('/t/')) { const r = await fetch(addr + p.slice(2)); a.statusCode = r.status; return a.end(Buffer.from(await r.arrayBuffer())); }
    const f = p.startsWith('/npm/') ? NPM + p.slice(4) : p.startsWith('/region/') ? REGION + p.slice(7) : p.startsWith('/v/') ? root + 'web/static/vendor/maplibre-gl' + p.slice(2) : root + 'app' + p;
    const m = /bytes=(\d+)-(\d+)/.exec(q.headers.range || ''); a.setHeader('content-type', T[extname(f)] ?? 'application/octet-stream');
    if (m) { const n = (await stat(f)).size, h = await open(f), b = Buffer.alloc(Math.min(+m[2], n - 1) - m[1] + 1); await h.read(b, 0, b.length, +m[1]); await h.close(); a.writeHead(206, { 'content-range': `bytes ${m[1]}-${+m[1] + b.length - 1}/${n}` }); return a.end(b); }
    a.end(await readFile(f));
  } catch { a.statusCode = 404; a.end(); }
});
await new Promise((r) => web.listen(0, '127.0.0.1', r)); const base = `http://127.0.0.1:${web.address().port}`;
const b = await chromium.launch({ executablePath: CHROME, args: ['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const SIZE = { width: 390, height: 760 }, p = await b.newPage({ viewport: SIZE, deviceScaleFactor: 2 });
p.on('pageerror', (e) => console.log(e.stack)); p.on('console', (m) => console.log(m.text().slice(0, 300)));
await mkdir(out, { recursive: true }); await p.goto(base);
const save = async (name, url) => { await writeFile(out + name, Buffer.from(url.split(',')[1], 'base64')); console.log(name); };
const info = JSON.parse(await readFile(out + 'pictures.json', 'utf8').catch(() => '{}'));

const MAPS = { paradise: [[-121.724, 46.8005], 12.75], slope: [[-121.724, 46.8005], 12.75, 1], region: [[-121.74, 46.8], 8.75, 0, [620, 760]], edge: [[-121.62, 46.632], 11.2], view: [[-121.737, 46.812], 10.9] };
if (!only || only === 'maps') {
  await p.evaluate(async () => {
    const o = location.origin, t = (await (await fetch('/map/style.json')).text()).replaceAll('{server}/file/map/', `pmtiles://${o}/region/basemap.pmtiles/`).replaceAll('{server}/file/terrain/', `pmtiles://${o}/region/dem.pmtiles/`).replaceAll('{map}', o + '/map').replaceAll('{server}', o + '/t');
    maplibregl.addProtocol('pmtiles', new pmtiles.Protocol().tile); window.map = new maplibregl.Map({ container: 'm', style: JSON.parse(t), center: [-121.7, 46.8], zoom: 9, preserveDrawingBuffer: true, attributionControl: false, fadeDuration: 0 });
    await new Promise((r) => map.once('load', r));
  });
  for (const [n, [center, zoom, slope, size]] of Object.entries(MAPS)) {
    await p.setViewportSize(size ? { width: size[0], height: size[1] } : SIZE); await p.waitForTimeout(300);
    const url = await p.evaluate(([center, zoom, slope]) => new Promise((r) => {
      const done = () => { clearTimeout(w); r(map.getCanvas().toDataURL('image/webp', 0.82)); }, w = setTimeout(() => { console.log('not idle'); done(); }, 25000);
      map.jumpTo({ center, zoom }); map.setLayoutProperty('slope', 'visibility', slope ? 'visible' : 'none'); map.once('idle', done);
    }), [center, zoom, slope]);
    await save(`map-${n}.webp`, url); info.maps = { ...info.maps, [n]: { center, zoom, size: size ?? [SIZE.width, SIZE.height] } };
  }
}
if (!only || only === 'photo' || only === 'board') {
  const r = await p.evaluate(async ({ only, SIZE, PAR, VIEW }) => {
    const RAD = Math.PI / 180, res = {}, data = await (await fetch('/proto/pair-picker/data.json')).json(), [LON0, LAT0] = data.origin, K = Math.cos(LAT0 * RAD), R = 6378137;
    const merc = (lat) => Math.log(Math.tan(Math.PI / 4 + lat * RAD / 2)), ll = (x, y) => [LON0 + x / (R * K * RAD), Math.atan(Math.sinh(merc(LAT0) + y / (R * K))) / RAD];
    const m2 = ([lon, lat]) => [(lon - LON0) * RAD * R * K, (merc(lat) - merc(LAT0)) * R * K];
    const webp = (cv, q = 0.82) => cv.toDataURL('image/webp', q);
    if (only !== 'photo') { // the board as photographed, and laid over the Paradise map
      const B = await import('/proto/pair-picker/board.js'), cv = B.drawBoard(data), s = document.createElement('canvas'); s.width = 1200; s.height = 900; s.getContext('2d').drawImage(cv, 0, 0, 1200, 900); res.board = webp(s);
      const src = cv.getContext('2d').getImageData(0, 0, 2400, 1800).data, o = document.createElement('canvas'); o.width = SIZE.width * 2; o.height = SIZE.height * 2; const c = o.getContext('2d'), im = c.createImageData(o.width, o.height), W = 512 * 2 ** PAR[1] * 2;
      const Q = [[345, 345], [2098, 266], [2176, 1486], [264, 1426]], inQ = (x, y) => Q.every((a, i) => { const b = Q[(i + 1) % 4]; return (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]) > 0; });
      const mx0 = (PAR[0][0] + 180) / 360 * W, my0 = (1 - merc(PAR[0][1]) / Math.PI) / 2 * W;
      for (let y = 0; y < o.height; y++) for (let x = 0; x < o.width; x++) {
        const lon = (mx0 + x - o.width / 2) / W * 360 - 180, lat = Math.atan(Math.sinh(Math.PI * (1 - 2 * (my0 + y - o.height / 2) / W))) / RAD, q = B.truePixel(m2([lon, lat])); if (!inQ(...q)) continue;
        const i = ((q[1] | 0) * 2400 + (q[0] | 0)) * 4, j = (y * o.width + x) * 4; for (let k = 0; k < 4; k++) im.data[j + k] = src[i + k];
      }
      c.putImageData(im, 0, 0); res.warped = webp(o, 0.8); const onB = (q) => B.truePixel(q).map((v, i) => +(v / B.SIZE[i]).toFixed(4));
      res.boardInfo = { quad: Q.map(([x, y]) => [x / 2400, y / 1800]), at: Object.fromEntries(Object.entries({ here: data.here, me: ME(data), ...Object.fromEntries(data.point.map((q) => [q.n, q.p])) }).map(([k, v]) => [k, onB(v)])), route: ROUTE(data).map(onB) };
    }
    function ME(d) { const r = ROUTE(d); return r[Math.floor(0.8 * r.length)]; } // where the person is in the pictures
    /** The Skyline loop's west side: from Paradise up to Panorama Point, nearest-neighbour through the trail's pieces. */
    function ROUTE(d) { const pts = d.path.filter((s) => s.n === 'Skyline Trail').flatMap((s) => { const r = []; for (let i = 0; i < s.l.length; i += 2) r.push([s.l[i], s.l[i + 1]]); return r; }); const o = [pts.reduce((a, q) => (Math.hypot(q[0] - d.here[0], q[1] - d.here[1]) < Math.hypot(a[0] - d.here[0], a[1] - d.here[1]) ? q : a))], left = new Set(pts); left.delete(o[0]); for (;;) { const a = o.at(-1); let b = null, n = 260; for (const q of left) { const k = Math.hypot(q[0] - a[0], q[1] - a[1]); if (k < n) { n = k; b = q; } } if (!b) break; left.delete(b); if (n > 4) o.push(b); } return o; }
    res.route = ROUTE(data).map(([x, y]) => ll(x, y).map((v) => +v.toFixed(6)));
    res.places = Object.fromEntries(data.point.map((q) => [q.n, ll(...q.p).map((v) => +v.toFixed(6))]));
    if (only !== 'board') {
      const arc = new pmtiles.PMTiles('/region/dem.pmtiles');
      const grid = async (z, w, s, e, n) => { // heights over a box, one array
        const N = 2 ** z, X = (l) => (l + 180) / 360 * N, Y = (l) => (1 - merc(l) / Math.PI) / 2 * N, x0 = Math.floor(X(w)), x1 = Math.floor(X(e)), y0 = Math.floor(Y(n)), y1 = Math.floor(Y(s)), W = (x1 - x0 + 1) * 512, H = (y1 - y0 + 1) * 512, g = new Float32Array(W * H).fill(NaN), jobs = [];
        for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) jobs.push([x, y]);
        await Promise.all(Array.from({ length: 8 }, async () => { while (jobs.length) { const [x, y] = jobs.pop(), t = await arc.getZxy(z, x, y); if (!t) continue; const b = await createImageBitmap(new Blob([t.data]), { colorSpaceConversion: 'none', premultiplyAlpha: 'none' }), k = new OffscreenCanvas(512, 512).getContext('2d'); k.drawImage(b, 0, 0); const d = k.getImageData(0, 0, 512, 512).data; for (let j = 0; j < 512; j++) for (let i = 0; i < 512; i++) { const q = (j * 512 + i) * 4; g[((y - y0) * 512 + j) * W + (x - x0) * 512 + i] = d[q] * 256 + d[q + 1] + d[q + 2] / 256 - 32768; } } }));
        return (lon, lat) => { const u = (X(lon) - x0) * 512 - 0.5, v = (Y(lat) - y0) * 512 - 0.5, i = Math.floor(u), j = Math.floor(v); if (i < 0 || j < 0 || i >= W - 1 || j >= H - 1) return NaN; const a = u - i, b = v - j, q = j * W + i; return (g[q] * (1 - a) + g[q + 1] * a) * (1 - b) + (g[q + W] * (1 - a) + g[q + W + 1] * a) * b; };
      };
      const fine = await grid(13, -121.84, 46.735, -121.64, 46.9), mid = await grid(11, -122.1, 46.6, -121.4, 47.1), far = await grid(8, -123.5, 46.2, -120.5, 48);
      const hgt = (lon, lat) => { let h = fine(lon, lat); if (h !== h) h = mid(lon, lat); if (h !== h) h = far(lon, lat); return h; };
      let CAM = [-121.7336, 46.7556]; for (let i = -40; i <= 40; i++) for (let j = -40; j <= 40; j++) { const q = [-121.7336 + i * 1e-4, 46.7556 + j * 1e-4]; if (hgt(...q) > hgt(...CAM)) CAM = q; } // the highest point of Pinnacle Peak
      const W = 1600, Hh = 1200, F = 1650, az0 = 354 * RAD, Y0 = 640, kx = 111320 * Math.cos(CAM[1] * RAD), ky = 111200, h0 = hgt(...CAM) + 6;
      const hash = (a, b) => { const s = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return s - Math.floor(s); }, noise = (x, y) => { const i = Math.floor(x), j = Math.floor(y), u = x - i, v = y - j, s = (t) => t * t * (3 - 2 * t); return (hash(i, j) * (1 - s(u)) + hash(i + 1, j) * s(u)) * (1 - s(v)) + (hash(i, j + 1) * (1 - s(u)) + hash(i + 1, j + 1) * s(u)) * s(v); };
      const cv = document.createElement('canvas'); cv.width = W; cv.height = Hh; const c = cv.getContext('2d'); let g = c.createLinearGradient(0, 0, 0, 900); g.addColorStop(0, '#4f86bd'); g.addColorStop(0.6, '#a9c9e2'); g.addColorStop(1, '#dfeaf0'); c.fillStyle = g; c.fillRect(0, 0, W, Hh);
      const im = c.getImageData(0, 0, W, Hh), D = im.data, top = new Float64Array(W), tops = [], sun = [-0.62, -0.42, 0.66]; // sun from the south-west, over the left shoulder
      for (let y = 0; y < 420; y++) for (let x = 0; x < W; x++) { const n = noise(x / 260 + 3, y / 46) * 0.6 + noise(x / 90, y / 20) * 0.3 + noise(x / 30, y / 9) * 0.1, a = Math.max(0, n - 0.56) * 1.9 * Math.min(1, (420 - y) / 200), i = (y * W + x) * 4; for (let k = 0; k < 3; k++) D[i + k] += (250 - D[i + k]) * Math.min(a, 0.75); }
      for (let x = 0; x < W; x++) {
        const dx = (x + 0.5 - W / 2) / F, n = Math.hypot(1, dx), az = az0 + Math.atan(dx), sx = Math.sin(az), sy = Math.cos(az); let y = Hh, gap = 0, lastD = 0; tops[x] = [];
        for (let d = 14; d < 95000; d *= 1.0022) {
          const lon = CAM[0] + d * sx / kx, lat = CAM[1] + d * sy / ky; let h = hgt(lon, lat); if (h !== h) continue; const e = Math.max(12, d * 0.0035), hx = hgt(lon + e / kx, lat), hy = hgt(lon, lat + e / ky), gx = (hx - h) / e, gy = (hy - h) / e, sl = Math.hypot(gx, gy), px = lon * kx, py = lat * ky;
          const wood = h < 1690 + 90 * noise(px / 160, py / 160) && sl < 1.1 && noise(px / 90 + 9, py / 90) > (h - 1250) / 900 ? 1 : 0; if (wood) { const cell = 7 + d / 700; h += (9 + 13 * hash(Math.floor(px / cell), Math.floor(py / cell))) * Math.min(1, d / 120); }
          const r = Y0 - F * (h - h0 - d * d * 0.87 / 2 / 6371000) / (d / n), yy = Math.max(0, Math.ceil(r)); if (yy >= y) { gap = 1; continue; }
          if (gap && lastD && d - lastD > 90 + lastD * 0.12) tops[x].push([y, lastD]); gap = 0;
          const l = Math.hypot(gx, gy, 1), li = Math.max(0, (-gx * sun[0] - gy * sun[1] + sun[2]) / l), t = noise(px / 40, py / 40) * 0.5 + noise(px / 13, py / 13) * 0.3 + noise(px / 5, py / 5) * 0.2, sn = Math.min(1, Math.max(0, (h - 1950 - 420 * (t - 0.4) - Math.max(0, sl - 0.75) * 1500) / 260));
          let C = wood ? [34, 52, 38] : h < 2050 ? [104 + 30 * t, 118 + 22 * t, 66 + 20 * t] : [112, 104, 98]; if (!wood && sl > 0.8) { const k = Math.min(1, (sl - 0.8) * 2.4); C = C.map((v, i) => v + ([116, 106, 98][i] - v) * k); }
          C = C.map((v) => v * (0.42 + 0.78 * li) * (0.78 + 0.44 * t)); const S = [236, 243, 250].map((v, i) => v * (0.62 + 0.42 * li) + (i === 2 ? 14 * (1 - li) : 0)); C = C.map((v, i) => v + (S[i] - v) * sn);
          const fog = 1 - Math.exp(-d / 42000); C = C.map((v, i) => Math.min(255, v + ([176, 201, 224][i] - v) * fog));
          for (let q = yy; q < y; q++) { const i = (q * W + x) * 4; D[i] = C[0]; D[i + 1] = C[1]; D[i + 2] = C[2]; } y = yy; lastD = d; if (!y) break;
        }
        tops[x].push([y, lastD]); top[x] = y;
      }
      c.putImageData(im, 0, 0); const s = document.createElement('canvas'); s.width = 1200; s.height = 900; const k = s.getContext('2d'); k.imageSmoothingQuality = 'high'; k.drawImage(cv, 0, 0, 1200, 900); res.photo = webp(s, 0.84);
      // Ridgelines: tops of nearer ground against farther ground, joined from column to column.
      const lines = [], live = []; for (let x = 0; x < W; x += 2) { const cand = tops[x].map((t) => ({ t, used: 0 })); for (const L of [...live]) { const [px, py, pd] = L.at(-1), q = cand.filter((v) => !v.used && Math.abs(v.t[0] - py) < 7 && Math.abs(Math.log(v.t[1] / pd)) < 0.35).sort((a, b) => Math.abs(a.t[0] - py) - Math.abs(b.t[0] - py))[0]; if (q) { q.used = 1; L.push([x, ...q.t]); } else if (x - px > 6) live.splice(live.indexOf(L), 1); } for (const v of cand) if (!v.used) { const L = [[x, ...v.t]]; lines.push(L); live.push(L); } }
      const thin = (l) => l.filter((_, i) => i % 3 === 0 || i === l.length - 1).map(([x, y]) => [+(x / W).toFixed(4), +(y / Hh).toFixed(4)]);
      const proj = ([lon, lat], up = 2) => { const E = (lon - CAM[0]) * kx, N = (lat - CAM[1]) * ky, z = N * Math.cos(az0) + E * Math.sin(az0), r = E * Math.cos(az0) - N * Math.sin(az0), d = Math.hypot(E, N), h = hgt(lon, lat) + up; let seen = z > 0; for (let t = 60; t < d - 60 && seen; t += Math.max(15, t * 0.004)) { const hh = hgt(CAM[0] + E * t / d / kx, CAM[1] + N * t / d / ky); if (hh > h0 + (h - h0) * t / d + 6) seen = false; } return [+((W / 2 + F * r / z) / W).toFixed(4), +((Y0 - F * (h - h0 - d * d * 0.87 / 2 / 6371000) / z) / Hh).toFixed(4), seen ? 1 : 0, Math.round(d), Math.round(h)]; };
      const dense = res.route.flatMap((a, i, l) => { const b = l[i + 1]; if (!b) return [a]; const n = Math.max(1, Math.ceil(Math.hypot((b[0] - a[0]) * kx, (b[1] - a[1]) * ky) / 25)); return Array.from({ length: n }, (_, k) => [a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n]); });
      res.photoInfo = { cam: CAM, height: Math.round(h0), bearing: 354, hfov: +(2 * Math.atan(W / 2 / F) / RAD).toFixed(1), skyline: Array.from(top).filter((_, i) => i % 6 === 0).map((y, i) => [+(i * 6 / W).toFixed(4), +(y / Hh).toFixed(4)]), ridges: lines.filter((l) => l.length > 24).map(thin), route: dense.map((q) => proj(q).slice(0, 3)), at: Object.fromEntries(Object.entries({ 'Mount Rainier': [-121.7604, 46.8529], 'Camp Muir': [-121.7328, 46.8357], 'Little Tahoma': [-121.7122, 46.8497], 'Gibraltar Rock': [-121.7457, 46.8424], me: ll(...ME(data)), ...res.places }).map(([k, v]) => [k, proj(v)])) };
      // The ground that is inside the photo's frame and not hidden, on the same cut-out as map-view.webp.
      { const [w, hh] = [SIZE.width * 2, SIZE.height * 2], A = 1200, step = 15, far = 24000, half = Math.atan(W / 2 / F), seen = new Uint8Array(A * (far / step));
        for (let a = 0; a < A; a++) { const t = -half + 2 * half * (a + 0.5) / A, n = 1 / Math.cos(t); let best = -9; for (let d = 45; d < far; d += step) { const g = hgt(CAM[0] + d * Math.sin(az0 + t) / kx, CAM[1] + d * Math.cos(az0 + t) / ky), e = (g - h0 - d * d * 0.87 / 2 / 6371000) / d; if (e !== e) continue; const y = Y0 - F * n * e; if (e >= best - 0.0005 && y < Hh && y > 0) seen[a * (far / step) + d / step | 0] = 1; best = Math.max(best, e); } }
        const o = document.createElement('canvas'); o.width = w; o.height = hh; const q = o.getContext('2d'), m = q.createImageData(w, hh), Z = 512 * 2 ** VIEW[1] * 2, mx = (VIEW[0][0] + 180) / 360 * Z, my = (1 - merc(VIEW[0][1]) / Math.PI) / 2 * Z;
        for (let y = 0; y < hh; y++) for (let x = 0; x < w; x++) { const lon = (mx + x - w / 2) / Z * 360 - 180, lat = Math.atan(Math.sinh(Math.PI * (1 - 2 * (my + y - hh / 2) / Z))) / RAD, E = (lon - CAM[0]) * kx, N = (lat - CAM[1]) * ky, d = Math.hypot(E, N); let t = Math.atan2(E, N) - az0; t = Math.atan2(Math.sin(t), Math.cos(t)); if (Math.abs(t) >= half || d >= far) continue; if (seen[Math.floor((t + half) / 2 / half * A) * (far / step) + d / step | 0]) m.data.set([122, 46, 194, 105], (y * w + x) * 4); }
        q.putImageData(m, 0, 0); res.sees = webp(o, 0.8); }
    }
    return res;
  }, { only, SIZE, PAR: MAPS.paradise, VIEW: MAPS.view });
  for (const k of ['board', 'warped', 'photo', 'sees']) if (r[k]) await save({ board: 'board.webp', warped: 'board-on-map.webp', photo: 'photo.webp', sees: 'viewshed.webp' }[k], r[k]);
  Object.assign(info, { route: r.route, places: r.places }); if (r.photoInfo) info.photo = r.photoInfo; if (r.boardInfo) info.board = r.boardInfo;
}
info.about = 'Map data (c) OpenStreetMap contributors, ODbL. Elevation: Mapterhorn. The landscape and the board are computed, not photographed.';
await writeFile(out + 'pictures.json', JSON.stringify(info)); await b.close(); srv.kill(); process.exit(0);
