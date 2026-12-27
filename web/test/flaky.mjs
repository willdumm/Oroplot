// DEM sources over a network that drops requests: failed reads are tried again, and a source
// that did not open is reopened by the next solve. Uses the built engine and real tiles.
// Build first (nix develop path:./nix -c web/build.sh), then:  node web/test/flaky.mjs
import { readFile } from 'node:fs/promises';
import assert from 'node:assert/strict';
import { Runner, PMTILES_URL } from '../dist/engine.js';

const wasm = await readFile(new URL('../dist/pkg/monoplot_wasm_bg.wasm', import.meta.url));
const realFetch = globalThis.fetch;
/** Requests to the planet archive still to drop, and those dropped. */
let toDrop = 0;
let dropped = 0;
globalThis.fetch = (url, ...rest) => {
  if (toDrop > 0 && String(url?.url ?? url).startsWith(PMTILES_URL)) {
    toDrop--;
    dropped++;
    return Promise.reject(new TypeError('Failed to fetch'));
  }
  return realFetch(url, ...rest);
};
const drop = (n) => { toDrop = n; dropped = 0; };
const PLACE = { lon: 7.7847, lat: 45.9839 };

// One dropped request while opening does not lose the source.
const a = new Runner({ wasm });
drop(1);
const opened = await a.handle('init');
assert.equal(dropped, 1);
assert.deepEqual(opened.sources.map((s) => s.ok), [true, true]);
// Nor does one dropped while reading a directory or a tile.
drop(1);
const { elev } = await a.handle('elevation', PLACE);
assert.equal(dropped, 1);
assert.ok(elev > 2500 && elev < 3500, `Gornergrat at ${elev} m`);

// A source that never opened is reported, and the next solve opens it.
const camera = { ...PLACE, alt: elev + 2, yaw: 250, pitch: 3, roll: 0, hfov_deg: 60, width: 512, height: 341 };
const { skyline: rows } = await a.handle('render', { camera });
const skyline = rows.map((y, x) => (y === null ? null : [x + 0.5, y])).filter((p, x) => p && x % 4 === 0);
const solve = { prior: { ...camera, yaw: 255 }, skyline, control: [], yaw_search_deg: 15 };
const b = new Runner({ wasm });
drop(Infinity);
const failed = await b.handle('init');
assert.deepEqual(failed.sources.map((s) => s.ok), [true, false]);
assert.match(failed.sources[1].error, /Failed to fetch/);
drop(0);
const r = await b.handle('solve', solve);
assert.deepEqual(r.sources.sources.map((s) => s.ok), [true, true]);
assert.ok(Math.abs(r.camera.yaw - camera.yaw) < 0.5, `yaw ${r.camera.yaw}`);
assert.equal((await b.handle('solve', solve)).sources, undefined);
console.log('flaky network test passed');
process.exit(0);
