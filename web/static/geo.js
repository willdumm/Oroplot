// Small geodesy / camera helpers shared by the UI modules.
export const DEG = Math.PI / 180;
export const R_EARTH = 6371008.8;

export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
export const wrap360 = (d) => ((d % 360) + 360) % 360;
export const wrap180 = (d) => wrap360(d + 180) - 180;

/** Point at `dist` metres along compass `bearing` degrees from lon/lat. Returns [lon, lat]. */
export function destination(lon, lat, bearing, dist) {
  const d = dist / R_EARTH, b = bearing * DEG, p1 = lat * DEG, l1 = lon * DEG;
  const p2 = Math.asin(Math.sin(p1) * Math.cos(d) + Math.cos(p1) * Math.sin(d) * Math.cos(b));
  const l2 = l1 + Math.atan2(Math.sin(b) * Math.sin(d) * Math.cos(p1), Math.cos(d) - Math.sin(p1) * Math.sin(p2));
  return [wrap180(l2 / DEG), p2 / DEG];
}

/** Initial compass bearing (deg, 0..360) from a to b, each [lon, lat]. */
export function bearingTo(a, b) {
  const p1 = a[1] * DEG, p2 = b[1] * DEG, dl = (b[0] - a[0]) * DEG;
  const y = Math.sin(dl) * Math.cos(p2);
  const x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
  return wrap360(Math.atan2(y, x) / DEG);
}

/** Metres per CSS pixel on a MapLibre map (512px tiles) at a latitude and zoom. */
export const metersPerPixel = (lat, zoom) => (78271.517 * Math.cos(lat * DEG)) / 2 ** zoom;

/** Screen pixels of error in a click on a feature (aim and identification). */
const CLICK_PX = 4;
/** σ (m) floor of a map position: the base map's own error. */
const MAP_FLOOR_M = 3;
/** σ (m, per axis) of a point clicked where one screen pixel spans `mPerPx` metres. */
export const clickSigma = (mPerPx) => Math.hypot(CLICK_PX * mPerPx, MAP_FLOOR_M);

/** Closed GeoJSON ring for a view cone (or full circle when yaw is null). */
export function conePolygon(lon, lat, yaw, hfov, radius) {
  const ring = [];
  if (yaw == null) {
    for (let i = 0; i <= 72; i++) ring.push(destination(lon, lat, i * 5, radius));
  } else {
    ring.push([lon, lat]);
    const n = 24;
    for (let i = 0; i <= n; i++) ring.push(destination(lon, lat, yaw - hfov / 2 + (hfov * i) / n, radius));
    ring.push([lon, lat]);
  }
  return { type: 'Feature', properties: {}, geometry: { type: 'Polygon', coordinates: [ring] } };
}

/**
 * Horizontal field of view (deg) from the 35mm-equivalent focal length.
 * The 35mm frame has a 43.27 mm diagonal; its long/short sides follow the image aspect,
 * and the image width maps to the long side for landscape, the short side for portrait.
 */
export function hfovFrom35mm(f35, width, height) {
  const diag = Math.hypot(36, 24);
  const a = Math.max(width, height) / Math.min(width, height);
  const long = (diag * a) / Math.hypot(1, a);
  const short = diag / Math.hypot(1, a);
  const w = width >= height ? long : short;
  return (2 * Math.atan(w / (2 * f35))) / DEG;
}

/** Colour for a distance in metres: warm (near) to cool (far), log scale 0.5 km .. 50 km. */
export function distColor(m, alpha = 1) {
  const t = clamp(Math.log(Math.max(m, 1) / 500) / Math.log(100), 0, 1);
  const hue = 25 + t * 235; // orange -> violet
  return `hsla(${hue.toFixed(0)}, 90%, ${(58 - 8 * t).toFixed(0)}%, ${alpha})`;
}

export const fmtDist = (m) => (m >= 1000 ? `${+(m / 1000).toFixed(m >= 10000 ? 0 : 1)} km` : `${Math.round(m)} m`);
