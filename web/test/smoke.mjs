// End-to-end smoke test: the built WASM engine with real Mapterhorn tiles.
// Build first (nix develop path:./nix -c web/build.sh), then:  node web/test/smoke.mjs
import { readFile } from 'node:fs/promises';
import assert from 'node:assert/strict';
import { Runner, PMTILES_URL } from '../dist/engine.js';
import { clickSigma, hfovFrom35mm } from '../dist/geo.js';

const wasm = await readFile(new URL('../dist/pkg/monoplot_wasm_bg.wasm', import.meta.url));
const log = (...a) => console.log(...a);
const progress = () => {};
const wrap = (d) => ((d + 180) % 360 + 360) % 360 - 180;
const ms = (x) => `${Math.round(x)} ms`;

const PLANET = { name: 'planet', kind: 'pmtiles-url', url: PMTILES_URL, encoding: 'terrarium', tile_size: 512, enabled: true };
const AWS_TERRARIUM = {
  name: 'AWS terrarium (xyz, 256 px PNG)', kind: 'xyz', encoding: 'terrarium', enabled: true,
  url: 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png', min_zoom: 0, max_zoom: 14, tile_size: 256,
};

/** Tiles fetched per zoom since `before` (a snapshot of runner.stats.byZoom). */
const snapshot = (r) => JSON.parse(JSON.stringify(r.stats.byZoom));
function zoomTable(r, before) {
  const rows = [];
  for (const [z, s] of Object.entries(r.stats.byZoom)) {
    const b = before[z] ?? { tiles: 0, present: 0 };
    if (s.tiles > b.tiles) rows.push(`z${z}: ${s.tiles - b.tiles} (${s.present - b.present} present)`);
  }
  return rows.join(', ');
}

/** The Gornergrat scenario: elevation, render, solve (known and unknown heading). Returns timings. */
async function gornergrat(label, runner, { blind = true } = {}) {
  const t0 = performance.now();
  const f0 = runner.stats.fetchMs;
  const before = snapshot(runner);
  const gg = await runner.handle('elevation', { lon: 7.7847, lat: 45.9839 }, progress);
  const camera = {
    lon: 7.7847, lat: 45.9839, alt: gg.elev + 2, yaw: 250, pitch: 3, roll: 0,
    hfov_deg: 60, width: 1024, height: 683,
  };
  const render = await runner.handle('render', { camera }, progress);
  const cols = render.skyline.filter((v) => v !== null).length;
  const afterRender = snapshot(runner);
  log(`[${label}] ground ${gg.elev.toFixed(1)} m; render: skyline ${cols}/${render.skyline.length} columns, ${render.ridges.length} ridge lines,`
    + ` wasm ${render.ms} ms, fetch ${render.fetch_ms} ms, ${render.tiles} tiles, ${render.rounds} rounds`);
  log(`[${label}]   tiles by zoom (elevation + render): ${zoomTable(runner, before)}`);
  assert.equal(render.skyline.length, camera.width);
  assert.ok(cols > 0.5 * camera.width, 'skyline should span most columns');
  assert.ok(render.ridges.length > 0 && render.ridges.every((r) => r.pts.length >= 3 && r.dist_m > 0));

  const skyline = render.skyline.map((y, x) => (y === null ? null : [x + 0.5, y])).filter((p, x) => p && x % 4 === 0);
  const prior = { ...camera, alt: null, yaw: camera.yaw + 15, pitch: camera.pitch + 2 };
  const solve = await runner.handle('solve', { prior, skyline, control: [], yaw_search_deg: 25 }, progress);
  assert.deepEqual(solve.verdict, { low: false, code: 'ok' });
  const dyaw = wrap(solve.camera.yaw - camera.yaw);
  const dpitch = solve.camera.pitch - camera.pitch;
  log(`[${label}] solve: yaw error ${dyaw.toFixed(3)}, pitch error ${dpitch.toFixed(3)}, misfit ${solve.misfit_px?.toFixed(2)} px,`
    + ` ${solve.inliers} inliers, wasm ${solve.ms} ms, fetch ${solve.fetch_ms} ms, ${solve.tiles} tiles, ${solve.rounds} rounds`);
  log(`[${label}]   tiles by zoom (solve): ${zoomTable(runner, afterRender)}`);
  assert.ok(Math.abs(dyaw) < 0.5 && Math.abs(dpitch) < 0.5, 'solve should recover the pose');

  let blindSolve = null;
  if (blind) {
    blindSolve = await runner.handle('solve', { prior: { ...prior, yaw: null }, skyline, control: [], yaw_search_deg: 25 }, progress);
    const d = wrap(blindSolve.camera.yaw - camera.yaw);
    log(`[${label}] solve (yaw unknown): yaw error ${d.toFixed(3)}, wasm ${blindSolve.ms} ms, ${blindSolve.tiles} tiles fetched`);
    assert.ok(Math.abs(d) < 1, 'a 360 degree search should find the heading');
  }
  log(`[${label}] total ${ms(performance.now() - t0)}, of which fetching ${ms(runner.stats.fetchMs - f0)};`
    + ` all tiles by zoom: ${zoomTable(runner, before)}`);
  return { camera, render, skyline, prior };
}

// ---- default sources: regional (z13-16) + planet (z0-12)
const runner = new Runner({ wasm });
let t = performance.now();
const init = await runner.handle('init');
log(`init: max_zoom ${init.max_zoom}, sources ${JSON.stringify(init.sources)} (${ms(performance.now() - t)})`);
assert.ok(init.sources.every((s) => s.ok));
assert.equal(init.max_zoom, 16);

const zermatt = await runner.handle('elevation', { lon: 7.7491, lat: 46.0207 }, progress);
log(`elevation Zermatt: ${zermatt.elev.toFixed(1)} m (wasm ${zermatt.ms} ms, fetch ${zermatt.fetch_ms} ms, ${zermatt.tiles} tiles, ${zermatt.rounds} rounds)`);
assert.ok(zermatt.elev > 1400 && zermatt.elev < 1800, `Zermatt elevation ${zermatt.elev}`);

const { camera, render, skyline, prior } = await gornergrat('default sources', runner);

const again = await runner.handle('render', { camera }, progress);
log(`render again: wasm ${again.ms} ms, ${again.tiles} tiles fetched, ${again.rounds} round(s)`);
assert.equal(again.tiles, 0);
assert.deepEqual(again.skyline, render.skyline);

// Project a short line (toward the Matterhorn) and a point.
const geojson = {
  type: 'FeatureCollection',
  features: [
    { type: 'Feature', id: 'line', geometry: { type: 'LineString', coordinates: [[7.74, 45.98], [7.70, 45.975], [7.66, 45.98]] } },
    { type: 'Feature', geometry: { type: 'Point', coordinates: [7.6586, 45.9763, 4478] } },
  ],
};
const proj = await runner.handle('project', { camera, geojson, drape: true }, progress);
log(`project: ${proj.features.map((f) => `${f.id} ${f.kind} [${f.runs.map((r) => `${r.visible ? 'vis' : 'hid'}:${r.pts.length}`).join(' ')}]`).join('; ')}`
  + ` (wasm ${proj.ms} ms, ${proj.tiles} tiles fetched)`);
assert.equal(proj.features.length, 2);
assert.ok(proj.features[0].runs.length > 0);

// detect on a synthetic image.
const [w, h] = [320, 200];
const rgba = new Uint8Array(w * h * 4);
for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
  const sky = y < 60 + 20 * Math.sin(x / 30);
  rgba.set(sky ? [140, 180, 235, 255] : [70, 60, 55, 255], (y * w + x) * 4);
}
const det = await runner.handle('detect', { width: w, height: h, rgba: rgba.buffer });
log(`detect: ${det.rows.filter((r) => r !== null).length}/${w} columns`);
assert.ok(det.rows.filter((r) => r !== null).length > 0.8 * w);

// lens_focal: an iPhone 6s still at the page's working size uses the sensor table.
const lens = await runner.handle('lens_focal', {
  width: 1024, height: 768, lens_model: 'iPhone 6s back camera 4.15mm f/2.2',
  focal_mm: 4.15, f35: 29, digital_zoom: null, frame_w: 4032, frame_h: 3024,
});
log(`lens_focal iPhone 6s: ${lens.source}, ${lens.focal_px.toFixed(1)} px, hfov ${lens.hfov_deg.toFixed(2)}°`);
assert.equal(lens.source, 'table');
assert.ok(Math.abs(lens.focal_px - (4.15 / 4.89) * 1024) < 1e-6);
assert.equal(await runner.handle('lens_focal', { width: 1024, height: 768 }), null);

// The page's own copies of two formulas agree with the engine.
const f35 = { f35: 26, frame_w: 4032, frame_h: 3024 };
const equivalent = await runner.handle('lens_focal', { width: 576, height: 1024, ...f35 });
assert.ok(Math.abs(equivalent.hfov_deg - hfovFrom35mm(f35.f35, 576, 1024, f35.frame_w, f35.frame_h)) < 1e-9);
assert.ok(Math.abs(await runner.handle('click_sigma', { m_per_px: 2.5 }) - clickSigma(2.5)) < 1e-9);

// The other calculations, with what the page sends for photos that say nothing.
const silent = { gps: null, alt: null, taken_s: null, model: null, down: null, gps_age_s: null, gps_error_m: null };
const noTags = { maker_note: null, taken: null, taken_fraction: null, taken_zone: null, gps_date: null, gps_time: null, gps_error_m: null };
assert.deepEqual(await runner.handle('photo_motion', { width: 4032, height: 3024, ...noTags }), { down: null, gps_age_s: null, gps_error_m: null });
assert.equal(await runner.handle('pair_track', { photos: [silent, silent] }), null);
const plain = { width: 1600, height: 1200, hfov_deg: 90, lens: { lens_model: null, focal_mm: null, f35: null, digital_zoom: null, frame_w: null, frame_h: null } };
assert.deepEqual((await runner.handle('pair_focals', { photos: [plain, { ...plain, hfov_deg: null }] })).map(Math.round), [800, 800]);

await assert.rejects(runner.handle('solve', { prior, skyline_rows: new Array(1024).fill(null), control: [] }), /too little skyline/);
await assert.rejects(runner.handle('nope'), /unknown op/);
await assert.rejects(runner.handle('render', { camera: { lon: 1 } }), /bad arguments/);

// ---- planet only, for comparison (a cold engine)
const planetOnly = new Runner({ wasm, sources: [PLANET] });
log('--- planet.pmtiles only (z <= 12), cold start');
await gornergrat('planet only', planetOnly, { blind: false });
const zPlanet = await planetOnly.handle('elevation', { lon: 7.7491, lat: 46.0207 }, progress);
log(`elevation Zermatt, planet only ${zPlanet.elev.toFixed(1)} m vs default sources ${zermatt.elev.toFixed(1)} m`);

// ---- set_sources: a 256 px PNG xyz source, and broken sources
log('--- set_sources');
const rep1 = await planetOnly.handle('set_sources', { sources: [AWS_TERRARIUM] });
log(`xyz source only: ${JSON.stringify(rep1.sources)}`);
assert.ok(rep1.sources[0].ok, rep1.sources[0].error);
const xyzElev = await planetOnly.handle('elevation', { lon: 7.7491, lat: 46.0207 }, progress);
log(`elevation Zermatt from the 256 px PNG xyz source: ${xyzElev.elev.toFixed(1)} m (${xyzElev.tiles} tiles, ${xyzElev.rounds} rounds)`);
assert.ok(Math.abs(xyzElev.elev - zPlanet.elev) < 80, 'xyz and planet elevations should agree');

const BROKEN_XYZ = { name: 'broken xyz', kind: 'xyz', url: 'http://127.0.0.1:9/{z}/{x}/{y}.png', min_zoom: 0, max_zoom: 12, tile_size: 256, enabled: true };
const BROKEN_PMTILES = { name: 'broken pmtiles', kind: 'pmtiles-url', url: 'https://download.mapterhorn.com/does-not-exist.pmtiles', enabled: true };
const BAD_TEMPLATE = { name: 'bad template', kind: 'xyz', url: 'https://example.com/tiles.png', min_zoom: 0, max_zoom: 5, tile_size: 256, enabled: true };
const rep2 = await planetOnly.handle('set_sources', { sources: [BROKEN_XYZ, BROKEN_PMTILES, BAD_TEMPLATE, { ...AWS_TERRARIUM, enabled: false }, PLANET] });
for (const s of rep2.sources) log(`  ${s.name}: ${s.ok ? 'ok' : `ERROR ${s.error}`}${s.enabled === false ? ' (disabled)' : ''}`);
assert.deepEqual(rep2.sources.map((s) => s.ok), [false, false, false, true, true]); // the disabled source is not an error
assert.ok(rep2.sources.slice(0, 3).every((s) => s.error));
const e2 = await planetOnly.handle('elevation', { lon: 7.7491, lat: 46.0207 }, progress);
assert.ok(Math.abs(e2.elev - zPlanet.elev) < 1e-6, 'the remaining planet source still works');
log(`with the broken sources left out, Zermatt is still ${e2.elev.toFixed(1)} m (${e2.tiles} tiles fetched)`);
// Setting the same sources again keeps the cached tiles.
await planetOnly.handle("set_sources", { sources: [BROKEN_XYZ, PLANET] });
const e2b = await planetOnly.handle("elevation", { lon: 7.7491, lat: 46.0207 }, progress);
assert.equal(e2b.tiles, 0, "unchanged sources keep their tiles");

// Everything failing leaves no sources: ops report an error rather than hanging.
const rep3 = await planetOnly.handle('set_sources', { sources: [BROKEN_XYZ] });
assert.equal(rep3.max_zoom, 0);
await assert.rejects(planetOnly.handle('elevation', { lon: 7.7, lat: 46 }), /no DEM sources/);

log(`tiles fetched in total (default runner): ${runner.stats.tilesFetched} (${(runner.stats.tileBytes / 1e6).toFixed(1)} MB), fetch time ${ms(runner.stats.fetchMs)}`);
log('smoke test passed');
