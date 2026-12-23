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
import { basis, rayAt } from './posecontrol.js';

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
      'hillshade-exaggeration': 0.5,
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

/**
 * A camera that renders just a part of another one's view, for zooming in without losing sharpness.
 * MapLibre has no off-centre projection, so the render camera turns towards the middle of the part and
 * a homography (two cameras at one spot differ by exactly that) puts its picture where it belongs.
 * cam: Camera JSON; frame: {left, top, width, height}, where the whole view lies in the pane (CSS px);
 * w, h: the pane's size. Returns { cam, vfov, w, h, matrix } (the element's size and CSS transform), or null if nothing shows.
 */
export function cropCamera(cam, frame, w, h) {
  const x0 = Math.max(0, frame.left), y0 = Math.max(0, frame.top);
  const x1 = Math.min(w, frame.left + frame.width), y1 = Math.min(h, frame.top + frame.height);
  if (x1 - x0 < 2 || y1 - y0 < 2) return null;
  const full = { ...cam, width: frame.width, height: frame.height };
  const ray = (x, y) => rayAt(full, x - frame.left, y - frame.top);
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const xm = (x0 + x1) / 2, ym = (y0 + y1) / 2, d = ray(xm, ym);
  const turned = { ...full, yaw: Math.atan2(d[0], d[1]) / DEG, pitch: Math.asin(Math.max(-1, Math.min(1, d[2]))) / DEG, roll: 0 };
  // Roll it so that "right" in the part stays "right".
  const b0 = basis(turned), dr = ray(xm + 1, ym);
  turned.roll = Math.atan2(-dot(dr, b0.up), dot(dr, b0.right)) / DEG;
  const A = basis(full), B = basis(turned);
  // Focal length that fits the part's corners into an element of the part's size.
  const rw = Math.ceil(x1 - x0), rh = Math.ceil(y1 - y0);
  let tx = 0, ty = 0;
  for (const [x, y] of [[x0, y0], [x1, y0], [x0, y1], [x1, y1]]) {
    const c = ray(x, y), z = dot(c, B.f);
    tx = Math.max(tx, Math.abs(dot(c, B.right) / z)); ty = Math.max(ty, Math.abs(dot(c, B.up) / z));
  }
  const kB = Math.min(rw / 2 / tx, rh / 2 / ty), kA = frame.width / 2 / Math.tan((cam.hfov_deg * DEG) / 2);
  // Element px (u, v, 1) -> world direction -> pane px.
  const cu = B.right.map((v) => v / kB), cv = B.up.map((v) => -v / kB), c1 = B.f.map((v, i) => v - (rw / 2) * cu[i] - (rh / 2) * cv[i]);
  const col = (c) => {
    const z = dot(c, A.f);
    return [kA * dot(c, A.right) + (frame.left + frame.width / 2) * z, -kA * dot(c, A.up) + (frame.top + frame.height / 2) * z, z];
  };
  const [a, b, c] = [col(cu), col(cv), col(c1)], n = c[2], q = (v) => (v / n).toFixed(12);
  const matrix = `matrix3d(${q(a[0])},${q(a[1])},0,${q(a[2])},${q(b[0])},${q(b[1])},0,${q(b[2])},0,0,1,0,${q(c[0])},${q(c[1])},0,1)`;
  return { cam: turned, vfov: (2 * Math.atan(rh / 2 / kB)) / DEG, w: rw, h: rh, matrix };
}

export class Terrain3D {
  #map; #host; #cam = null; #view = null; #raf = 0; #size = ''; #styleTok = 0; #dead = false; #kind = null;

  constructor(host, { style = 'shaded', onError, onIdle, antialias = true } = {}) {
    ensureProtocol();
    this.#host = host;
    this.onError = onError; this.onIdle = onIdle;
    const ml = window.maplibregl;
    this.#map = new ml.Map({
      container: host,
      style: { version: 8, sources: {}, layers: [] },
      center: [8, 46], zoom: 10, pitch: 90, trackResize: false, minZoom: -4, maxZoom: 24, minPitch: 0, maxPitch: 180,
      interactive: false, attributionControl: false, fadeDuration: 0, centerClampedToGround: false,
      pixelRatio: Math.min(window.devicePixelRatio || 1, 2),
      canvasContextAttributes: { antialias },
    });
    this.#map.on('error', (e) => { if (!this.#dead) this.onError?.(e?.error?.message || 'terrain view error'); });
    this.#map.on('idle', () => this.onIdle?.());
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
    this.#cam = cam; this.#queue();
  }
  /** Where the whole camera view lies in the pane ({left, top, width, height}, CSS px) and the pane's size. */
  setView(frame, w, h) { this.#view = { frame, w, h }; this.#queue(); }
  #queue() {
    if (!this.#raf) this.#raf = requestAnimationFrame(() => { this.#raf = 0; this.#apply(); });
  }

  #apply() {
    const m = this.#map, v = this.#view;
    if (!this.#cam || !v || this.#dead) return;
    const crop = cropCamera(this.#cam, v.frame, v.w, v.h);
    if (!crop) return;
    const { cam } = crop, size = `${crop.w}x${crop.h}`, resized = size !== this.#size;
    if (resized) {
      this.#size = size;
      this.#host.style.width = `${crop.w}px`; this.#host.style.height = `${crop.h}px`;
      m.resize();
    }
    this.#host.style.transform = crop.matrix;
    m.setVerticalFieldOfView(crop.vfov);
    const o = m.calculateCameraOptionsFromCameraLngLatAltRotation([cam.lon, cam.lat], cam.alt, cam.yaw, 90 + cam.pitch, ROLL_SIGN * cam.roll);
    m.jumpTo(o);
    if (resized) m.redraw(); // resizing cleared the canvas: no blank frame
  }

  destroy() {
    this.#dead = true;
    cancelAnimationFrame(this.#raf);
    this.#map.remove();
  }
}
