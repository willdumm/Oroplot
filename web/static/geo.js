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
/** The engine's `click_sigma`, without the wait for it: σ (m, per axis) of a point clicked where one screen pixel spans `mPerPx` metres. */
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
 * Horizontal field of view (deg) of a width x height image from the 35mm-equivalent focal
 * length. The equivalent maps the 43.27 mm diagonal of 35mm film onto the diagonal of the
 * frame the camera recorded, which need not be this image: phones keep the sensor's value
 * and its EXIF pixel dimensions (ExifImageWidth/Height) on stills cropped to 16:9, and
 * editors crop or resize without updating either. Give that frame as frameW x frameH; the
 * image is taken to be a centred crop of it, scaled so that it spans the frame along one
 * axis. Without a frame (or with an unusable one) the image itself is the frame.
 * The same as the engine's `lens_focal` without a sensor table, to have it before the engine is loaded.
 */
export function hfovFrom35mm(f35, width, height, frameW, frameH) {
  let fw = frameW > 0 && frameH > 0 ? frameW : width;
  let fh = frameW > 0 && frameH > 0 ? frameH : height;
  // The EXIF dimensions may be those of the stored image before the orientation tag rotates it.
  if (fw !== fh && width !== height && (fw > fh) !== (width > height)) [fw, fh] = [fh, fw];
  const scale = Math.max(width / fw, height / fh); // image px per frame px
  const fPx = (f35 * Math.hypot(fw, fh) * scale) / Math.hypot(36, 24);
  return (2 * Math.atan(width / (2 * fPx))) / DEG;
}

/** Colour for a distance in metres: warm (near) to cool (far), log scale 0.5 km .. 50 km. */
export function distColor(m, alpha = 1) {
  const t = clamp(Math.log(Math.max(m, 1) / 500) / Math.log(100), 0, 1);
  const hue = 25 + t * 235; // orange -> violet
  return `hsla(${hue.toFixed(0)}, 90%, ${(58 - 8 * t).toFixed(0)}%, ${alpha})`;
}

export const fmtDist = (m) => (m >= 1000 ? `${+(m / 1000).toFixed(m >= 10000 ? 0 : 1)} km` : `${Math.round(m)} m`);
