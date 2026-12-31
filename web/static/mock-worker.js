// Mock engine worker implementing PROTOCOL.md with fake but plausible data.
// Used when the page URL has ?mock. Not geometrically faithful: just good enough to exercise the UI.
const DEG = Math.PI / 180;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// Fake terrain height (m) and fake horizon elevation angle (deg) per compass azimuth.
const ground = (lon, lat) => 1500 + 500 * Math.sin(lon * 90) + 350 * Math.cos(lat * 120);
const horizon = (az, k = 0) => 4 + 3 * Math.sin((az + k * 40) * DEG * 3) + 1.6 * Math.sin((az + k * 17) * DEG * 11) + k * 1.5;
const mPerDegLat = 111320;
const covered = (lon, lat) => lat > -60 && lat < 75;

function focal(cam) { return (cam.width / 2) / Math.tan((cam.hfov_deg * DEG) / 2); }

// Pixel for an (azimuth, elevation) direction from the camera, including pitch/roll.
function dirToPx(cam, az, el) {
  const f = focal(cam);
  const dyaw = ((az - cam.yaw + 540) % 360) - 180;
  if (Math.abs(dyaw) > 85) return null;
  const x = Math.tan(dyaw * DEG) * f;
  const y = (Math.tan((el - cam.pitch) * DEG) * f) / Math.cos(dyaw * DEG);
  const r = -cam.roll * DEG; // visually rotate scene counter-clockwise for clockwise roll
  const xr = x * Math.cos(r) - y * Math.sin(r), yr = x * Math.sin(r) + y * Math.cos(r);
  return [cam.width / 2 + xr, cam.height / 2 - yr];
}

function skylineRows(cam, k = 0) {
  const f = focal(cam), rows = [];
  for (let x = 0; x < cam.width; x++) {
    const az = cam.yaw + Math.atan((x - cam.width / 2) / f) / DEG;
    const p = dirToPx(cam, az, horizon(az, k));
    rows.push(p ? Math.round(p[1]) : null);
  }
  return rows;
}

function projectPoint(cam, lon, lat, z) {
  const e = (lon - cam.lon) * mPerDegLat * Math.cos(cam.lat * DEG), n = (lat - cam.lat) * mPerDegLat;
  const u = z - cam.alt, dist = Math.hypot(e, n);
  if (dist < 5) return null;
  const az = (Math.atan2(e, n) / DEG + 360) % 360, el = Math.atan2(u, dist) / DEG;
  const px = dirToPx(cam, az, el);
  if (!px) return null;
  return { px, hidden: dist > 3500 && el < horizon(az) - 1.5 };
}

// Pretend to open each enabled source; a URL containing "bad" fails, to exercise the error UI.
function describeSources(sources) {
  const list = (sources && sources.length ? sources : [{ name: 'Mapterhorn regional', kind: 'mapterhorn-regional', enabled: true }, { name: 'Mapterhorn planet', kind: 'pmtiles-url', enabled: true }]);
  const out = list.filter((s) => s.enabled).map((s) => {
    if (/bad/.test(s.url || '')) return { name: s.name, ok: false, error: 'mock: could not fetch (CORS?)' };
    const hi = s.kind === 'mapterhorn-regional' ? 17 : s.kind === 'xyz' ? s.max_zoom : 12;
    return { name: s.name, ok: true, min_zoom: s.kind === 'xyz' ? s.min_zoom : 0, max_zoom: hi };
  });
  return { max_zoom: Math.max(12, ...out.filter((s) => s.ok).map((s) => s.max_zoom)), sources: out };
}

const ops = {
  async init({ sources } = {}, post) {
    post('loading mock engine');
    await sleep(300);
    return describeSources(sources);
  },
  async set_sources({ sources }) {
    await sleep(200);
    return describeSources(sources);
  },
  async elevation({ lon, lat }) {
    return { elev: covered(lon, lat) ? ground(lon, lat) : null };
  },
  async lens_focal() {
    return null; // no sensor table in the mock: the page keeps its 35 mm-equivalent FOV
  },
  async detect({ width, height, rgba, hints }, post) {
    post('detecting skyline');
    await sleep(400);
    void rgba;
    const rows = [];
    for (let x = 0; x < width; x++) {
      const t = x / width;
      const y = height * (0.38 + 0.08 * Math.sin(t * 9) + 0.04 * Math.sin(t * 31 + 1) + 0.03 * Math.sin(t * 3));
      rows.push(hints?.[x] != null ? hints[x] : x > width * 0.93 && x < width * 0.95 ? null : Math.round(y));
    }
    return { rows, uncertain: false, diffuse_share: 0 };
  },
  async solve({ prior, skyline_rows, control, altitude, location_radius_m }, post) {
    post('fetching 42 terrain tiles');
    await sleep(500);
    post(prior.yaw == null ? 'searching all headings' : 'searching headings');
    await sleep(600);
    post('refining pose');
    await sleep(500);
    if (!covered(prior.lon, prior.lat)) throw new Error('location is outside terrain coverage');
    const jitter = (a) => (Math.random() - 0.5) * a;
    const camera = {
      ...prior,
      lon: prior.lon + jitter(0.0006), lat: prior.lat + jitter(0.0004),
      alt: (prior.alt ?? ground(prior.lon, prior.lat) + 1.6) + jitter(8),
      yaw: (prior.yaw ?? 137) + jitter(2),
      pitch: 1.2 + jitter(0.6), roll: jitter(0.8),
      hfov_deg: prior.hfov_deg + jitter(1.5),
    };
    const agl_m = camera.alt - ground(camera.lon, camera.lat);
    return { camera, verdict: { low: false, code: 'ok' }, misfit_px: +(2.4 + Math.random() * 1.5 + (control.length ? 0 : 1)).toFixed(2), inliers: Math.round((skyline_rows.length / 4) * 0.86), agl_m, height_searched: altitude === 'search', location_searched: location_radius_m > 0, moved_m: location_radius_m > 0 ? Math.round(location_radius_m * 0.3) : null, ms: 1650 };
  },
  async render({ camera }) {
    await sleep(40);
    const ridges = [[0, 2000], [1, 6500], [2, 18000]].map(([k, d]) => {
      const rows = skylineRows(camera, k - 1.2);
      const pts = [];
      for (let x = 0; x < rows.length; x += 6) if (rows[x] != null) pts.push([x, rows[x] + k * 18]);
      return { pts, dist_m: d };
    });
    return { skyline: skylineRows(camera), ridges };
  },
  // Mock: march the camera ray over the fake ground (1500 m +- 850 m), 25 m steps out to 20 km; null on sky.
  async unproject({ camera: cam, px }) {
    const f = focal(cam), x = px[0] - cam.width / 2, y = cam.height / 2 - px[1], r = cam.roll * DEG;
    const xr = x * Math.cos(r) - y * Math.sin(r), yr = x * Math.sin(r) + y * Math.cos(r); // undo the roll of dirToPx
    const az = cam.yaw + Math.atan(xr / f) / DEG, el = cam.pitch + Math.atan((yr * Math.cos(Math.atan(xr / f))) / f) / DEG;
    const c = Math.cos(el * DEG), s = Math.sin(el * DEG);
    for (let d = 25; d < 20000; d += 25) {
      const run = d * c, lon = cam.lon + (run * Math.sin(az * DEG)) / (mPerDegLat * Math.cos(cam.lat * DEG)), lat = cam.lat + (run * Math.cos(az * DEG)) / mPerDegLat;
      const z = cam.alt + d * s;
      if (z <= ground(lon, lat)) return { hit: { lon, lat, alt: ground(lon, lat) } };
    }
    return { hit: null };
  },
  async project({ camera, geojson, drape = true }) {
    await sleep(30);
    const features = [];
    for (const f of geojson.features) {
      const g = f.geometry, id = String(f.id ?? f.properties?.id);
      const kind = g.type === 'Point' ? 'point' : g.type === 'LineString' ? 'line' : g.type === 'Polygon' ? 'polygon' : null;
      if (!kind) continue;
      const coords = g.type === 'Point' ? [g.coordinates] : g.type === 'LineString' ? g.coordinates : g.coordinates[0];
      const runs = [];
      let cur = null;
      for (const c of coords) {
        const z = (drape ? ground(c[0], c[1]) : 0) + (c[2] || 0);
        const p = projectPoint(camera, c[0], c[1], z);
        if (!p) { cur = null; continue; }
        if (!cur || cur.visible === p.hidden) {
          const prev = cur;
          cur = { pts: [], visible: !p.hidden };
          if (prev && prev.pts.length) cur.pts.push(prev.pts[prev.pts.length - 1]);
          runs.push(cur);
        }
        cur.pts.push(p.px);
      }
      features.push({ id, kind, runs });
    }
    return { features };
  },
};

self.onmessage = async (e) => {
  const { id, op, args } = e.data;
  try {
    if (!ops[op]) throw new Error(`unknown op: ${op}`);
    const result = await ops[op](args, (progress) => self.postMessage({ id, progress }));
    self.postMessage({ id, ok: true, result });
  } catch (err) {
    self.postMessage({ id, ok: false, error: String(err.message || err) });
  }
};
