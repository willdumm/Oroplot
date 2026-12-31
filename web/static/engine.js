// Engine operations shared by worker.js and the node smoke test (test/smoke.mjs).
//
// The WASM engine is synchronous but terrain tiles arrive asynchronously, so
// every op is a miss-and-retry loop: run the op, fetch the tiles it reported
// missing from the DEM sources, add them, rerun. See PROTOCOL.md ("DEM sources").

import { FetchSource, PMTiles, FileSource, SharedPromiseCache, EtagMismatch, findTile, zxyToTileId } from './vendor/pmtiles.js';
// A cross-origin isolated page (SharedArrayBuffer) gets the multi-threaded build (pkg-mt/:
// rayon over a pool of nested workers); anywhere else, the single-threaded one. Imported
// in Runner.loadWasm, not at the top level: a top-level await would hold up worker.js's
// onmessage and lose the first requests.
const threaded = globalThis.crossOriginIsolated === true;
let Engine, detect_skyline_rgba, calc, tile_image_size;

export const PMTILES_URL = 'https://download.mapterhorn.com/planet.pmtiles';
/** High-resolution (z13 and finer) tiles live in one archive per z6 parent tile. */
export const REGIONAL_URL = (x, y) => `https://download.mapterhorn.com/6-${x}-${y}.pmtiles`;
/** Finest zoom used from the built-in high-resolution source. (The planet archive ends at z12.) */
export const MAX_ZOOM = 16;
/** Tiles at this zoom and finer are looked up in the per-z6 regional archives. */
const REGIONAL_MIN_ZOOM = 13;
const MAX_ROUNDS = 8;
/** A registration from motion needs about five: it refines candidates that move onto new terrain. */
const MAX_REGISTER_ROUNDS = 16;
const REGISTER_OPS = new Set(['clip_register', 'pair_register']);
const FETCH_CONCURRENCY = 16;
const FETCH_ATTEMPTS = 3;
// Archive reads are latency-bound (~0.5 s per range request, almost regardless of size),
// so tiles that sit near each other in an archive are read with one request.
/** Largest gap between two tiles still read in one request (the gap's bytes are dropped). */
const RUN_MAX_GAP = 64 << 10;
/** Most bytes one request may cover. */
const RUN_MAX_BYTES = 4 << 20;
const TERRAIN_OPS = new Set(['elevation', 'solve', 'render', 'project', 'unproject', 'clip_register', 'pair_register']);
/** Calculations that need no terrain. */
const CALC_OPS = new Set(['lens_focal', 'photo_motion', 'pair_track', 'pair_focals', 'click_sigma']);
const TILE_TYPE_PNG = 2;
const TILE_TYPE_WEBP = 4;

const now = () => globalThis.performance.now();
const EMPTY = new Uint8Array(0);

/** The default source list: Mapterhorn's regional archives, then the planet archive. */
export const defaultSources = () => [
  { name: 'Mapterhorn high-resolution', kind: 'mapterhorn-regional', encoding: 'terrarium', max_zoom: MAX_ZOOM, enabled: true },
  { name: 'Mapterhorn planet', kind: 'pmtiles-url', url: PMTILES_URL, encoding: 'terrarium', tile_size: 512, enabled: true },
];

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function withRetries(what, fn) {
  let lastErr;
  for (let attempt = 0; attempt < FETCH_ATTEMPTS; attempt++) {
    try {
      return await fn();
    } catch (e) {
      lastErr = e;
      await sleep(200 * 2 ** attempt);
    }
  }
  throw new Error(`${what}: ${lastErr?.message ?? lastErr}`);
}

/**
 * pmtiles' cache of headers and directories, less the reads that failed: it would keep
 * those too, and answer every later try with the same error.
 */
class ArchiveCache extends SharedPromiseCache {
  async getHeader(source) {
    try {
      return await super.getHeader(source);
    } catch (e) {
      this.cache.delete(source.getKey());
      throw e;
    }
  }

  async getDirectory(source, offset, length, header, signal) {
    try {
      return await super.getDirectory(source, offset, length, header, signal);
    } catch (e) {
      this.cache.delete(`${source.getKey()}|${header.etag || ''}|${offset}|${length}`);
      throw e;
    }
  }
}

/** Runs fn on each item, at most n at a time. */
async function eachLimit(items, n, fn) {
  let next = 0;
  const worker = async () => {
    while (next < items.length) await fn(items[next++]);
  };
  await Promise.all(Array.from({ length: Math.min(n, items.length) }, worker));
}

/**
 * Where a tile's bytes are in a PMTiles archive: `{ archive, header, offset, length }`,
 * or null when the archive has no such tile. Follows PMTiles.getZxyAttempt.
 */
async function locateTile(archive, z, x, y) {
  const attempt = async () => {
    const header = await archive.cache.getHeader(archive.source);
    if (z < header.minZoom || z > header.maxZoom) return null;
    const id = zxyToTileId(z, x, y);
    let [offset, length] = [header.rootDirectoryOffset, header.rootDirectoryLength];
    for (let depth = 0; depth <= 3; depth++) {
      const dir = await archive.cache.getDirectory(archive.source, offset, length, header);
      const e = findTile(dir, id);
      if (!e) return null;
      if (e.runLength > 0) return { archive, header, offset: header.tileDataOffset + e.offset, length: e.length };
      [offset, length] = [header.leafDirectoryOffset + e.offset, e.length];
    }
    throw new Error('maximum directory depth exceeded');
  };
  try {
    return await attempt();
  } catch (e) {
    if (!(e instanceof EtagMismatch)) throw e;
    // The archive changed: reread its header, as getZxy does.
    await archive.cache.invalidate(archive.source);
    return attempt();
  }
}

/**
 * Groups located tiles (`{ at: locateTile(...) }`) into runs that one range request can read:
 * same archive, sorted by offset, gaps of at most RUN_MAX_GAP, at most RUN_MAX_BYTES each.
 */
function tileRuns(tiles) {
  const byArchive = new Map();
  for (const t of tiles) {
    const list = byArchive.get(t.at.archive) ?? [];
    list.push(t);
    byArchive.set(t.at.archive, list);
  }
  const runs = [];
  for (const list of byArchive.values()) {
    list.sort((a, b) => a.at.offset - b.at.offset);
    let run = null;
    for (const t of list) {
      const { offset, length } = t.at;
      const end = Math.max(run?.end ?? 0, offset + length);
      if (run && offset - run.end <= RUN_MAX_GAP && end - run.offset <= RUN_MAX_BYTES) {
        run.end = end;
        run.tiles.push(t);
      } else {
        run = { at: t.at, offset, end: offset + length, tiles: [t] };
        runs.push(run);
      }
    }
  }
  return runs;
}

/**
 * A range-request source for an archive URL that bypasses the browser's HTTP cache.
 * Chromium lets one request at a time use a URL's cache entry, so concurrent range reads
 * of one archive would otherwise run one after another (~0.35 s apart).
 */
function uncachedSource(url) {
  const source = new FetchSource(url);
  source.chromeWindowsNoCache = true; // pmtiles' switch for fetching with cache: 'no-store'
  return source;
}

/** Most tile-decoding workers (see DecodePool); fewer on machines with fewer cores. */
const DECODE_WORKERS = 4;

/**
 * Workers that decode tiles with the engine's own decoder (decode-worker.js), so that tiles
 * decode in parallel and off the engine's thread while the rest of a round downloads.
 * Only where workers can start workers (browsers); elsewhere the engine decodes on arrival.
 */
class DecodePool {
  static create() {
    if (typeof Worker !== 'function' || typeof navigator === 'undefined') return null;
    const n = Math.max(1, Math.min(DECODE_WORKERS, (navigator.hardwareConcurrency ?? 2) - 1));
    return new DecodePool(n);
  }

  constructor(n) {
    /** Request id -> [worker, resolve]. */
    this.pending = new Map();
    this.nextId = 0;
    this.broken = false;
    this.workers = Array.from({ length: n }, () => {
      const w = new Worker(new URL('./decode-worker.js', import.meta.url), { type: 'module' });
      w.onmessage = ({ data }) => {
        this.pending.get(data.id)?.[1](data.elevations);
        this.pending.delete(data.id);
      };
      // A worker that fails (e.g. cannot load) answers null for its tiles, and the pool stops.
      w.onerror = () => {
        this.broken = true;
        for (const [id, [pw, resolve]] of this.pending) {
          if (pw === w) {
            resolve(null);
            this.pending.delete(id);
          }
        }
      };
      return w;
    });
  }

  /** Elevations of a non-empty tile (Float32Array), or null if it was not decoded. */
  decode(bytes, encoding) {
    if (this.broken) return Promise.resolve(null);
    const id = this.nextId++;
    const w = this.workers[id % this.workers.length];
    return new Promise((resolve) => {
      this.pending.set(id, [w, resolve]);
      w.postMessage({ id, bytes, encoding });
    });
  }
}

/** Tile containing a lon/lat at a zoom. */
function lonLatToTile(lon, lat, z) {
  const n = 2 ** z;
  const x = Math.floor(((lon + 180) / 360) * n);
  const s = Math.tan((lat * Math.PI) / 180);
  const y = Math.floor(((1 - Math.asinh(s) / Math.PI) / 2) * n);
  return [Math.min(n - 1, Math.max(0, x)), Math.min(n - 1, Math.max(0, y))];
}

/**
 * A DEM source as the engine sees it. Subclasses implement open() and get(); PMTiles
 * sources also implement locate() (see locateTile), which lets nearby tiles share a request.
 */
class DemSource {
  constructor(cfg) {
    this.cfg = cfg;
    this.name = cfg.name ?? cfg.kind;
    this.encoding = cfg.encoding ?? 'terrarium';
    this.minZoom = 0;
    this.maxZoom = 0;
    this.tileSize = 512;
  }

  /** Identity for the engine: tiles are kept across set_sources while this stays the same. */
  get key() {
    return `${this.cfg.kind}|${this.identity()}`;
  }

  /** Engine-side description (see SourceConfig in the engine crate). */
  get engineConfig() {
    return { key: this.key, min_zoom: this.minZoom, max_zoom: this.maxZoom, encoding: this.encoding, tile_size: this.tileSize };
  }
}

class PmtilesDemSource extends DemSource {
  identity() {
    return this.cfg.kind === 'pmtiles-file'
      ? `${this.cfg.file?.name}:${this.cfg.file?.size}:${this.cfg.file?.lastModified}`
      : this.cfg.url;
  }

  async open(cache) {
    const { kind, url, file } = this.cfg;
    if (kind === 'pmtiles-file') {
      if (!file) throw new Error('no file given');
      // A file's key is its name, so files do not share the URL cache.
      this.archive = new PMTiles(new FileSource(file));
    } else {
      if (!url) throw new Error('no URL given');
      this.archive = new PMTiles(uncachedSource(url), cache);
    }
    const h = await withRetries('could not open the archive', () => this.archive.getHeader());
    if (h.tileType !== TILE_TYPE_PNG && h.tileType !== TILE_TYPE_WEBP) {
      throw new Error('the archive does not hold PNG or WebP tiles');
    }
    this.minZoom = this.cfg.min_zoom ?? h.minZoom;
    this.maxZoom = this.cfg.max_zoom ?? h.maxZoom;
    this.tileSize = this.cfg.tile_size ?? (await this.probeTileSize(h));
  }

  /** Reads the edge length of the first tile found near the archive centre. */
  async probeTileSize(h) {
    const zooms = [...new Set([h.minZoom, Math.min(Math.max(h.centerZoom, h.minZoom), h.maxZoom), h.maxZoom])];
    for (const z of zooms) {
      const [x, y] = lonLatToTile(h.centerLon, h.centerLat, z);
      const t = await this.archive.getZxy(z, x, y);
      if (t) {
        const size = tile_image_size(new Uint8Array(t.data));
        if (size) return size;
      }
    }
    throw new Error('could not read a tile to find the tile size; give tile_size');
  }

  async get(z, x, y) {
    if (z < this.minZoom || z > this.maxZoom) return EMPTY;
    const t = await this.archive.getZxy(z, x, y);
    return t ? new Uint8Array(t.data) : EMPTY;
  }

  async locate(z, x, y) {
    if (z < this.minZoom || z > this.maxZoom) return null;
    return locateTile(this.archive, z, x, y);
  }
}

/** Mapterhorn's per-z6 archives (z13+). A missing archive is remembered. */
class RegionalDemSource extends DemSource {
  identity() {
    return this.cfg.url_template ?? 'mapterhorn';
  }

  async open(cache) {
    this.cache = cache;
    this.urlFor = this.cfg.url_template ? (x, y) => this.cfg.url_template.replace('{x}', x).replace('{y}', y) : REGIONAL_URL;
    this.minZoom = Math.max(this.cfg.min_zoom ?? REGIONAL_MIN_ZOOM, REGIONAL_MIN_ZOOM);
    this.maxZoom = this.cfg.max_zoom ?? MAX_ZOOM;
    this.tileSize = 512;
    /** z6 key -> Promise<PMTiles | null> (null: no such archive). */
    this.archives = new Map();
  }

  archiveFor(z, x, y) {
    const px = x >> (z - 6);
    const py = y >> (z - 6);
    const key = `${px}-${py}`;
    let p = this.archives.get(key);
    if (!p) {
      p = (async () => {
        const a = new PMTiles(uncachedSource(this.urlFor(px, py)), this.cache);
        try {
          await a.getHeader();
          return a;
        } catch (e) {
          // A missing archive is remembered; other failures are retried next time.
          if (/\b(404|403)\b/.test(String(e?.message))) return null;
          this.archives.delete(key);
          throw e;
        }
      })();
      this.archives.set(key, p);
    }
    return p;
  }

  async get(z, x, y) {
    if (z < this.minZoom || z > this.maxZoom) return EMPTY;
    const archive = await this.archiveFor(z, x, y);
    const t = archive && (await archive.getZxy(z, x, y));
    return t ? new Uint8Array(t.data) : EMPTY;
  }

  async locate(z, x, y) {
    if (z < this.minZoom || z > this.maxZoom) return null;
    const archive = await this.archiveFor(z, x, y);
    return archive && locateTile(archive, z, x, y);
  }
}

/** A `{z}/{x}/{y}` URL template. */
class XyzDemSource extends DemSource {
  identity() {
    return this.cfg.url;
  }

  async open() {
    const { url, min_zoom: minZoom, max_zoom: maxZoom, tile_size: tileSize } = this.cfg;
    if (!url || !/\{z\}/.test(url) || !/\{x\}/.test(url) || !/\{y\}/.test(url)) {
      throw new Error('the URL template must contain {z}, {x} and {y}');
    }
    if (!Number.isInteger(minZoom) || !Number.isInteger(maxZoom) || minZoom < 0 || maxZoom < minZoom) {
      throw new Error('min_zoom and max_zoom are required');
    }
    if (tileSize !== 256 && tileSize !== 512) throw new Error('tile_size must be 256 or 512');
    this.minZoom = minZoom;
    this.maxZoom = maxZoom;
    this.tileSize = tileSize;
    // Reachability check: a missing tile (404) is fine, a network or server error is not.
    const res = await withRetries('could not reach the tile server', () => this.request(minZoom, 0, 0));
    if (res.status >= 500 || res.status === 401) throw new Error(`the tile server answered ${res.status}`);
  }

  request(z, x, y) {
    return fetch(this.cfg.url.replace('{z}', z).replace('{x}', x).replace('{y}', y));
  }

  async get(z, x, y) {
    if (z < this.minZoom || z > this.maxZoom) return EMPTY;
    return withRetries(`tile ${z}/${x}/${y}`, async () => {
      const res = await this.request(z, x, y);
      if (res.status === 404 || res.status === 204 || res.status === 410) return EMPTY;
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      return new Uint8Array(await res.arrayBuffer());
    });
  }
}

const SOURCE_KINDS = {
  'pmtiles-url': PmtilesDemSource,
  'pmtiles-file': PmtilesDemSource,
  'mapterhorn-regional': RegionalDemSource,
  xyz: XyzDemSource,
};

export class Runner {
  /**
   * @param {object} [o]
   * @param {BufferSource|URL|string|WebAssembly.Module} [o.wasm] wasm module or bytes;
   *   by default fetched next to pkg/monoplot_wasm.js (pkg-mt/ when cross-origin isolated).
   * @param {object[]} [o.sources] initial DEM sources (default: defaultSources()).
   */
  constructor({ wasm, sources } = {}) {
    this.wasm = wasm;
    this.initialSources = sources;
    this.engine = null;
    this.cache = new ArchiveCache();
    /** Every listed source as openSource left it. */
    this.opened = [];
    /** Open sources, in engine slot order. */
    this.active = [];
    this.report = { max_zoom: 0, sources: [] };
    this.wasmPromise = null;
    /** Cumulative counters, for diagnostics. */
    this.stats = { tilesFetched: 0, fetchMs: 0, tileBytes: 0, byZoom: {} };
    /** Tile-decoding workers (DecodePool), started at the first fetch; null where unavailable. */
    this.decoder = undefined;
  }

  /** Loads the wasm module once. */
  loadWasm() {
    this.wasmPromise ??= (async () => {
      const m = await (threaded ? import('./pkg-mt/monoplot_wasm.js') : import('./pkg/monoplot_wasm.js'));
      ({ Engine, detect_skyline_rgba, calc, tile_image_size } = m);
      await m.default(this.wasm === undefined ? undefined : { module_or_path: this.wasm });
      if (threaded) await m.initThreadPool(Math.max(1, navigator.hardwareConcurrency || 1));
      this.engine = new Engine();
    })().catch((e) => {
      this.wasmPromise = null;
      throw e;
    });
    return this.wasmPromise;
  }

  /** Opens the sources and gives them to the engine. Sources that fail to open are reported and left out. */
  async setSources(list) {
    await this.loadWasm();
    return this.useSources(await Promise.all(list.map((cfg) => this.openSource(cfg))));
  }

  /** Opens one source: `{ cfg, entry, source? }`, with its line of the report in `entry`. */
  async openSource(cfg) {
    const entry = { name: cfg.name ?? cfg.kind ?? 'source', ok: false, enabled: cfg.enabled !== false };
    if (!entry.enabled) return { cfg, entry: { ...entry, ok: true } };
    const Kind = SOURCE_KINDS[cfg.kind];
    try {
      if (!Kind) throw new Error(`unknown source kind '${cfg.kind}'`);
      if (cfg.encoding && !['terrarium', 'mapbox'].includes(cfg.encoding)) throw new Error(`unknown encoding '${cfg.encoding}'`);
      const source = new Kind(cfg);
      await source.open(this.cache);
      Object.assign(entry, { ok: true, min_zoom: source.minZoom, max_zoom: source.maxZoom, tile_size: source.tileSize });
      return { cfg, entry, source };
    } catch (e) {
      entry.error = String(e?.message ?? e);
      return { cfg, entry };
    }
  }

  /** Tries again to open the sources that failed. Returns the new report if any now works. */
  async reopenFailed(progress) {
    if (this.opened.every((o) => o.entry.ok)) return null;
    progress('reopening terrain sources');
    const opened = await Promise.all(this.opened.map((o) => (o.entry.ok ? o : this.openSource(o.cfg))));
    if (!opened.some((o, i) => o.entry.ok && !this.opened[i].entry.ok)) return null;
    const report = this.useSources(opened);
    return report.max_zoom > 0 ? report : null;
  }

  /** Gives opened sources to the engine and reports on them. */
  useSources(opened) {
    this.opened = opened;
    const sources = opened.filter((o) => o.source).map((o) => o.source);
    // The engine rejects an inconsistent list (e.g. a 256 px source with no zoom 1); report that source instead.
    try {
      this.engine.set_sources(JSON.stringify(sources.map((s) => s.engineConfig)));
    } catch (e) {
      this.engine.set_sources('[]');
      this.active = [];
      for (const o of opened) if (o.source) Object.assign(o.entry, { ok: false, error: String(e?.message ?? e) });
      this.report = { max_zoom: 0, sources: opened.map((o) => o.entry) };
      return this.report;
    }
    this.active = sources;
    this.report = {
      max_zoom: sources.reduce((m, s) => Math.max(m, s.maxZoom), 0),
      sources: opened.map((o) => o.entry),
    };
    return this.report;
  }

  /** Opens the initial sources once. */
  init() {
    this.initPromise ??= this.setSources(this.initialSources ?? defaultSources()).catch((e) => {
      this.initPromise = null;
      throw e;
    });
    return this.initPromise;
  }

  /** Handles one protocol request and returns its `result`. */
  async handle(op, args = {}, progress = () => {}) {
    switch (op) {
      case 'init':
        if (args.sources) {
          this.initPromise = this.setSources(args.sources);
        }
        return this.init();
      case 'set_sources':
        this.initPromise = this.setSources(args.sources ?? []);
        return this.initPromise;
      case 'detect': {
        await this.loadWasm();
        const { width, height, rgba, hints } = args;
        return JSON.parse(detect_skyline_rgba(width, height, new Uint8Array(rgba), hints ? JSON.stringify(hints) : ''));
      }
      case 'clip_start':
        await this.loadWasm();
        return this.engine.clip_start() ?? null;
      case 'clip_frame':
        return this.engine.clip_frame(args.width, args.height, new Uint8Array(args.grey));
      case 'clip_solve':
        return JSON.parse(this.engine.clip_solve(args.focal_px));
      case 'pair_start':
        await this.loadWasm();
        return this.engine.pair_start() ?? null;
      case 'pair_photo':
        return this.engine.pair_photo(args.width, args.height, new Uint8Array(args.grey));
      case 'pair_solve':
        return JSON.parse(this.engine.pair_solve(...args.focal_px));
      default:
        if (CALC_OPS.has(op)) {
          await this.loadWasm();
          return JSON.parse(calc(op, JSON.stringify(args)));
        }
        if (!TERRAIN_OPS.has(op)) throw new Error(`unknown op '${op}'`);
        await this.init();
        if (op === 'solve' || REGISTER_OPS.has(op)) {
          // Without one of its sources a solve can land anywhere: try them again first.
          const sources = await this.reopenFailed(progress);
          const r = await this.runTerrainOp(op, args, progress);
          return sources ? { ...r, sources } : r;
        }
        return this.runTerrainOp(op, args, progress);
    }
  }

  /** Runs a terrain op with the miss-and-retry loop. Adds timing fields to the result. */
  async runTerrainOp(op, args, progress) {
    const argsJson = JSON.stringify(args);
    const maxRounds = REGISTER_OPS.has(op) ? MAX_REGISTER_ROUNDS : MAX_ROUNDS;
    let wasmMs = 0;
    let fetchMs = 0;
    let tiles = 0;
    let rounds = 0;
    for (;;) {
      rounds++;
      let out = null;
      let err = null;
      const t0 = now();
      try {
        out = this.engine.run(op, argsJson);
      } catch (e) {
        err = e;
      }
      wasmMs += now() - t0;
      const wanted = this.engine.take_wanted();
      if (wanted.length === 0 || rounds >= maxRounds) {
        // A run that still lacked tiles after the last round is returned as is.
        if (err) throw err instanceof Error ? err : new Error(String(err));
        return { ...JSON.parse(out), ms: Math.round(wasmMs), fetch_ms: Math.round(fetchMs), tiles, rounds };
      }
      const t1 = now();
      await this.fetchTiles(wanted, progress);
      const dt = now() - t1;
      fetchMs += dt;
      this.stats.fetchMs += dt;
      tiles += wanted.length / 4;
    }
  }

  /**
   * Fetches flat `[source, z, x, y, ...]` tiles and adds them to the engine (empty = absent).
   * Tiles of PMTiles sources are first located in their archives, then read in runs (tileRuns).
   */
  async fetchTiles(flat, progress) {
    const total = flat.length / 4;
    const tiles = Array.from({ length: total }, (_, i) => {
      const [s, z, x, y] = [flat[4 * i], flat[4 * i + 1], flat[4 * i + 2], flat[4 * i + 3]];
      return { s, z, x, y, source: this.active[s], what: `${this.active[s].name}: tile ${z}/${x}/${y}` };
    });
    let done = 0;
    progress(`fetching ${total} terrain tiles`);
    if (this.decoder === undefined) this.decoder = DecodePool.create();
    const add = (t, bytes, elevations = null) => {
      if (elevations) this.engine.add_tile_decoded(t.s, t.z, t.x, t.y, bytes, elevations);
      else this.engine.add_tile(t.s, t.z, t.x, t.y, bytes);
      this.stats.tilesFetched++;
      this.stats.tileBytes += bytes.length;
      const zs = (this.stats.byZoom[t.z] ??= { tiles: 0, present: 0, bytes: 0 });
      zs.tiles++;
      zs.present += bytes.length > 0;
      zs.bytes += bytes.length;
      if (++done % 32 === 0 && done < total) progress(`fetching ${total} terrain tiles (${done} done)`);
    };
    const decodeAndAdd = async (t, bytes) =>
      add(t, bytes, bytes.length && this.decoder ? await this.decoder.decode(bytes, t.source.encoding) : null);
    const getOne = async (t) => decodeAndAdd(t, await withRetries(t.what, () => t.source.get(t.z, t.x, t.y)));

    const located = tiles.filter((t) => t.source.locate);
    await eachLimit(located, FETCH_CONCURRENCY, async (t) => {
      t.at = await withRetries(t.what, () => t.source.locate(t.z, t.x, t.y));
    });
    for (const t of located) if (!t.at) add(t, EMPTY);

    const decoding = [];
    const readRun = async (run) => {
      const { archive, header } = run.at;
      const res = await withRetries(`${run.tiles[0].source.name}: ${run.tiles.length} tiles`, async () => {
        try {
          return await archive.source.getBytes(run.offset, run.end - run.offset, undefined, header.etag);
        } catch (e) {
          if (e instanceof EtagMismatch) return null;
          throw e;
        }
      });
      if (!res) {
        // The archive changed after the tiles were located: get them one by one (getZxy rereads the header).
        await archive.cache.invalidate(archive.source);
        for (const t of run.tiles) await getOne(t);
        return;
      }
      for (const t of run.tiles) {
        const start = t.at.offset - run.offset;
        const data = await archive.decompress(res.data.slice(start, start + t.at.length), header.tileCompression);
        // Decoding does not hold up the next request.
        decoding.push(decodeAndAdd(t, new Uint8Array(data)));
      }
    };
    // Largest runs first, so that the last requests to finish are short ones.
    const runs = tileRuns(located.filter((t) => t.at)).sort((a, b) => b.end - b.offset - (a.end - a.offset));
    const jobs = [
      ...runs.map((run) => () => readRun(run)),
      ...tiles.filter((t) => !t.source.locate).map((t) => () => getOne(t)),
    ];
    await eachLimit(jobs, FETCH_CONCURRENCY, (job) => job());
    await Promise.all(decoding);
  }
}
