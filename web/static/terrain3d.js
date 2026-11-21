// A second, non-interactive MapLibre map used as a GPU terrain renderer, drawn from a Camera JSON
// (see PROTOCOL.md) so it can sit exactly over the photo.
//
// Camera mapping (MapLibre GL JS 5.6; the free-camera API is not in this build):
//   - Camera JSON has a horizontal FOV; MapLibre's FOV is vertical: tan(v/2) = tan(h/2) * H/W.
//   - map.calculateCameraOptionsFromCameraLngLatAltRotation(lngLat, alt, bearing, pitch, roll) gives the
//     center/zoom/elevation for a camera at lngLat/alt (metres above the DEM datum, same as `alt`).
//   - Our pitch is 0 = horizontal, up positive. MapLibre pitch is 0 = straight down, so pitch_ml = 90 + pitch.
//   - bearing = yaw (compass). Roll is passed through (sign checked against the engine, see ROLL_SIGN).
import * as pmtiles from './vendor/pmtiles.js';
import { DEG } from './geo.js';

const DEM_URL = 'pmtiles://https://download.mapterhorn.com/planet.pmtiles';
const LIBERTY = 'https://tiles.openfreemap.org/styles/liberty';
export const ROLL_SIGN = 1;

export const MAPTERHORN_ATTR = '<a href="https://mapterhorn.com" target="_blank" rel="noopener">Terrain: Mapterhorn</a>';
export const OFM_ATTR = '<a href="https://openfreemap.org" target="_blank" rel="noopener">OpenFreeMap</a> '
  + '&copy; <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors';

let protocolReady = false;
function ensureProtocol() {
  if (protocolReady) return;
  const p = new pmtiles.Protocol();
  window.maplibregl.addProtocol('pmtiles', p.tile);
  protocolReady = true;
}

const demSource = () => ({
  type: 'raster-dem', url: DEM_URL, encoding: 'terrarium', tileSize: 512, maxzoom: 12,
  attribution: MAPTERHORN_ATTR,
});

const SKY = {
  'sky-color': '#7fa9d8', 'horizon-color': '#dbe6f0', 'fog-color': '#cfdbe6',
  'sky-horizon-blend': 0.6, 'horizon-fog-blend': 0.7, 'fog-ground-blend': 0.75, 'atmosphere-blend': 0,
};

function hillshadeLayer() {
  return {
    id: 'hs', type: 'hillshade', source: 'hs',
    paint: {
      'hillshade-method': 'multidirectional',
      'hillshade-exaggeration': 0.9,
      'hillshade-shadow-color': '#2b2f36',
      'hillshade-highlight-color': '#ffffff',
      'hillshade-accent-color': '#4a4f5a',
      'hillshade-illumination-anchor': 'viewport',
      'hillshade-illumination-direction': 335,
    },
  };
}

export const STYLE_KINDS = [
  { id: 'shaded', label: 'Shaded terrain', attr: [MAPTERHORN_ATTR] },
  { id: 'map', label: 'Map', attr: [MAPTERHORN_ATTR, OFM_ATTR] },
];

let libertyCache = null;
async function buildStyle(kind) {
  const base = { version: 8, sources: { dem: demSource(), hs: demSource() }, terrain: { source: 'dem', exaggeration: 1 }, sky: SKY };
  if (kind === 'map') {
    libertyCache ||= fetch(LIBERTY).then((r) => { if (!r.ok) throw new Error(`style HTTP ${r.status}`); return r.json(); });
    const lib = JSON.parse(JSON.stringify(await libertyCache));
    lib.sources.dem = demSource(); lib.sources.hs = demSource();
    lib.terrain = base.terrain; lib.sky = SKY;
    delete lib.projection;
    lib.layers = lib.layers.map((l) => (l.type === 'symbol' ? { ...l, layout: { ...l.layout, visibility: 'none' } } : l));
    lib.layers.push({
      id: 'hs', type: 'hillshade', source: 'hs',
      paint: { 'hillshade-method': 'multidirectional', 'hillshade-exaggeration': 0.45, 'hillshade-shadow-color': '#20242b', 'hillshade-highlight-color': '#ffffff', 'hillshade-illumination-anchor': 'viewport' },
    });
    return lib;
  }
  base.layers = [
    { id: 'bg', type: 'background', paint: { 'background-color': '#b9b6a8' } },
    hillshadeLayer(),
  ];
  return base;
}

export class Terrain3D {
  #map; #host; #cam = null; #raf = 0; #ro; #styleTok = 0; #dead = false; #kind = null;

  constructor(host, { style = 'shaded', onError, onIdle, antialias = true } = {}) {
    ensureProtocol();
    this.#host = host;
    this.onError = onError; this.onIdle = onIdle;
    const ml = window.maplibregl;
    this.#map = new ml.Map({
      container: host,
      style: { version: 8, sources: {}, layers: [] },
      center: [8, 46], zoom: 10, pitch: 90, minZoom: -4, maxZoom: 24, minPitch: 0, maxPitch: 180,
      interactive: false, attributionControl: false, fadeDuration: 0, centerClampedToGround: false,
      pixelRatio: Math.min(window.devicePixelRatio || 1, 2),
      canvasContextAttributes: { antialias },
    });
    this.#map.on('error', (e) => { if (!this.#dead) this.onError?.(e?.error?.message || 'terrain view error'); });
    this.#map.on('idle', () => this.onIdle?.());
    this.#ro = new ResizeObserver(() => { this.#map.resize(); this.#apply(); });
    this.#ro.observe(host);
    this.setStyle(style);
  }

  get map() { return this.#map; }
  get kind() { return this.#kind; }

  async setStyle(kind) {
    const tok = ++this.#styleTok;
    this.#kind = kind;
    try {
      const style = await buildStyle(kind);
      if (this.#dead || tok !== this.#styleTok) return;
      this.#map.setStyle(style, { diff: false });
      this.#map.once('style.load', () => this.#apply());
    } catch (e) { this.onError?.(`The ${kind === 'map' ? 'map' : 'terrain'} style could not be loaded (${e.message}).`); }
  }

  /** Camera JSON: {lon, lat, alt, yaw, pitch, roll, hfov_deg}. Applied on the next animation frame. */
  setCamera(cam) {
    this.#cam = cam;
    if (!this.#raf) this.#raf = requestAnimationFrame(() => { this.#raf = 0; this.#apply(); });
  }

  #apply() {
    const cam = this.#cam, m = this.#map;
    if (!cam || this.#dead) return;
    const c = m.getContainer(), w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    const vfov = 2 * Math.atan(Math.tan((cam.hfov_deg * DEG) / 2) * (h / w)) / DEG;
    m.setVerticalFieldOfView(vfov);
    const o = m.calculateCameraOptionsFromCameraLngLatAltRotation([cam.lon, cam.lat], cam.alt, cam.yaw, 90 + cam.pitch, ROLL_SIGN * cam.roll);
    m.jumpTo(o);
  }

  /** Ground height under a lon/lat as drawn by this view (null while tiles are missing). */
  elevationAt(lon, lat) {
    try { return this.#map.queryTerrainElevation([lon, lat]); } catch { return null; }
  }

  destroy() {
    this.#dead = true;
    cancelAnimationFrame(this.#raf);
    this.#ro.disconnect();
    this.#map.remove();
  }
}
