// Makes the files of one offline region: elevation (Mapterhorn) with the whole horizon, and a basemap (Protomaps).
//   node app/tools/make-region.mjs <lat> <lon> <width, km> <basemap.pmtiles> <out dir>
// Needs the npm package `pmtiles`; set PMTILES to its index.js if it isn't installed here.
import { open, mkdir, writeFile } from 'node:fs/promises';
import { gzipSync } from 'node:zlib';
const { PMTiles, zxyToTileId, findTile } = await import(process.env.PMTILES ?? 'pmtiles');
const [lat, lon, width] = process.argv.slice(2, 5).map(Number), [basemap, out] = process.argv.slice(5);

class File { // the package's own file source is for browsers
  constructor(path) { this.path = path; }
  getKey() { return this.path; }
  async getBytes(at, n) { this.file ??= await open(this.path); const b = Buffer.alloc(n); await this.file.read(b, 0, n, at); return { data: b.buffer.slice(b.byteOffset, b.byteOffset + n) }; }
}
/** The tile's stored bytes, still compressed as in the archive. */
async function raw(archive, z, x, y) {
  const h = await archive.getHeader(), id = zxyToTileId(z, x, y);
  if (z < h.minZoom || z > h.maxZoom) return null;
  for (let depth = 0, at = h.rootDirectoryOffset, n = h.rootDirectoryLength; depth < 4; depth++) {
    const e = findTile(await archive.cache.getDirectory(archive.source, at, n, h), id);
    if (!e) return null;
    if (e.runLength) return Buffer.from((await archive.source.getBytes(h.tileDataOffset + e.offset, e.length)).data);
    at = h.leafDirectoryOffset + e.offset; n = e.length;
  }
}
const box = km => { const dy = km / 111.2, dx = dy / Math.cos(lat * Math.PI / 180); return [lon - dx, lat - dy, lon + dx, lat + dy]; };
function cover(km, z) {
  const n = 2 ** z, [w, s, e, t] = box(km), X = l => Math.floor((l + 180) / 360 * n), Y = p => Math.floor((1 - Math.asinh(Math.tan(p * Math.PI / 180)) / Math.PI) / 2 * n), r = [];
  for (let x = X(w); x <= X(e); x++) for (let y = Y(t); y <= Y(s); y++) r.push([z, x, y]);
  return r;
}
async function fetchAll(list, get) {
  const got = [];
  for (let i = 0; i < list.length; i += 16) for (const [t, b] of await Promise.all(list.slice(i, i + 16).map(async t => [t, await get(...t)]))) if (b) got.push([t, b]);
  return got;
}
const varint = n => { const b = []; while (n > 127) { b.push(n % 128 | 128); n = Math.floor(n / 128); } b.push(n); return b; };
/** One PMTiles v3 file with a single directory. */
async function write(name, tiles, { type, tileCompression, bounds, metadata }) {
  const list = tiles.map(([t, b]) => [zxyToTileId(...t), b]).sort((a, b) => a[0] - b[0]), zooms = tiles.map(([t]) => t[0]);
  let last = 0, at = 0; const ids = [], lengths = [], offsets = [];
  for (const [id, b] of list) { ids.push(...varint(id - last)); last = id; lengths.push(...varint(b.length)); offsets.push(...varint(at ? 0 : 1)); at += b.length; }
  const root = gzipSync(Buffer.from([...varint(list.length), ...ids, ...list.map(() => 1), ...lengths, ...offsets]), { level: 9 }), meta = gzipSync(JSON.stringify(metadata)), h = Buffer.alloc(127);
  h.write('PMTiles'); h[7] = 3;
  const data = 127 + root.length + meta.length;
  [127, root.length, 127 + root.length, meta.length, data, 0, data, at, list.length, list.length, list.length].forEach((v, i) => h.writeBigUInt64LE(BigInt(v), 8 + 8 * i));
  h[96] = 1; h[97] = 2; h[98] = tileCompression; h[99] = type; h[100] = Math.min(...zooms); h[101] = Math.max(...zooms); h[118] = 10;
  [[102, bounds[0]], [106, bounds[1]], [110, bounds[2]], [114, bounds[3]], [119, lon], [123, lat]].forEach(([o, v]) => h.writeInt32LE(Math.round(v * 1e7), o));
  const bytes = Buffer.concat([h, root, meta, ...list.map(t => t[1])]);
  await writeFile(`${out}/${name}`, bytes);
  console.log(`${name}: ${list.length} tiles, ${(bytes.length / 1e6).toFixed(1)} MB, directory ${root.length} bytes`);
}

await mkdir(out, { recursive: true });
const half = width / 2, planet = new PMTiles('https://download.mapterhorn.com/planet.pmtiles'), regional = {};
// Zooms above 12 are in one file per z6 tile, which may not exist.
const fine = async (z, x, y) => { const k = `${x >> z - 6}-${y >> z - 6}`; try { return await raw(regional[k] ??= new PMTiles(`https://download.mapterhorn.com/6-${k}.pmtiles`), z, x, y); } catch (e) { if (/404/.test(e)) return null; throw e; } };
const dem = [];
for (const [z, beyond] of [[5, 150], [6, 150], [7, 150], [8, 150], [9, 83], [10, 42], [11, 21], [12, 10]]) dem.push(...await fetchAll(cover(half + beyond, z), (...t) => raw(planet, ...t)));
dem.push(...await fetchAll(cover(half, 13), fine));
await write('dem.pmtiles', dem, { type: 4, tileCompression: 1, bounds: box(half + 150), metadata: { attribution: 'Mapterhorn', encoding: 'terrarium' } });

const base = new PMTiles(new File(basemap)), map = [];
for (let z = 0; z <= 14; z++) map.push(...await fetchAll(cover(z < 9 ? half + 150 : half, z), (...t) => raw(base, ...t)));
const info = await base.getMetadata(), bh = await base.getHeader();
await write('basemap.pmtiles', map, { type: 1, tileCompression: bh.tileCompression, bounds: box(half + 150), metadata: { attribution: 'Protomaps, OpenStreetMap', vector_layers: info.vector_layers } });
await writeFile(`${out}/region.json`, JSON.stringify({ name: process.env.NAME ?? 'Region', center: [lon, lat], bounds: box(half) }));
process.exit(0);
