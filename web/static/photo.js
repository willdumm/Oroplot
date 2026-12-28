// Photo loading: EXIF orientation, working-size downscale, EXIF metadata.
import { parse } from './vendor/exifr/full.esm.mjs';
import { hfovFrom35mm } from './geo.js';

export const MAX_WORK = 1024;

function downscale(src, sw, sh, tw, th) {
  // Halve repeatedly so large photos do not alias.
  let cur = src, cw = sw, ch = sh;
  while (cw / 2 >= tw && ch / 2 >= th) {
    const c = document.createElement('canvas');
    c.width = Math.round(cw / 2); c.height = Math.round(ch / 2);
    const g = c.getContext('2d');
    g.imageSmoothingQuality = 'high';
    g.drawImage(cur, 0, 0, c.width, c.height);
    cur = c; cw = c.width; ch = c.height;
  }
  const out = document.createElement('canvas');
  out.width = tw; out.height = th;
  const g = out.getContext('2d', { willReadFrequently: true });
  g.imageSmoothingQuality = 'high';
  g.drawImage(cur, 0, 0, tw, th);
  return out;
}

function num(v) {
  if (Array.isArray(v) || ArrayBuffer.isView(v)) v = v[0];
  return typeof v === 'number' && Number.isFinite(v) ? v : null;
}

export async function readExif(file, W, H) {
  let t = null;
  try {
    t = await parse(file, { tiff: true, exif: true, gps: true, mergeOutput: true });
  } catch { /* no or broken EXIF is fine */ }
  t = t || {};
  const out = { gps: null, alt: null, heading: null, hfov: null, f35: null, date: null, make: t.Make || null, model: t.Model || null };
  // Raw focal fields for the engine's `lens_focal` op (sensor table, then the 35 mm path below).
  out.lens = {
    lens_model: typeof t.LensModel === 'string' ? t.LensModel : null,
    focal_mm: num(t.FocalLength), f35: num(t.FocalLengthIn35mmFormat), digital_zoom: num(t.DigitalZoomRatio),
    frame_w: num(t.ExifImageWidth), frame_h: num(t.ExifImageHeight),
  };
  const lat = num(t.latitude), lon = num(t.longitude);
  if (lat != null && lon != null && Math.abs(lat) <= 90 && Math.abs(lon) <= 180) out.gps = { lat, lon };
  const alt = num(t.GPSAltitude);
  if (alt != null) out.alt = num(t.GPSAltitudeRef) === 1 ? -alt : alt;
  out.heading = num(t.GPSImgDirection);
  const f35 = num(t.FocalLengthIn35mmFormat);
  if (f35 && f35 > 0) {
    out.f35 = f35;
    out.hfov = hfovFrom35mm(f35, W, H, num(t.ExifImageWidth), num(t.ExifImageHeight));
  }
  const d = t.DateTimeOriginal || t.CreateDate || t.DateTime;
  if (d) out.date = d instanceof Date ? d : new Date(d);
  return out;
}

// ---------- HEIC / HEIF ----------
const HEIC_BRANDS = new Set(['heic', 'heix', 'heim', 'heis', 'hevc', 'hevx', 'hevm', 'hevs', 'mif1', 'msf1']);

/** True if the file's ISO-BMFF "ftyp" box names a HEIC/HEIF brand. The extension and MIME type are not trusted. */
export async function isHeic(file) {
  const head = new Uint8Array(await file.slice(0, 64).arrayBuffer());
  if (head.length < 16) return false;
  const tag = (o) => String.fromCharCode(...head.subarray(o, o + 4));
  if (tag(4) !== 'ftyp') return false;
  const size = Math.min((head[0] << 24 | head[1] << 16 | head[2] << 8 | head[3]) >>> 0, head.length);
  const major = tag(8);
  if (major === 'avif' || major === 'avis') return false; // AVIF lists mif1 as a compatible brand; browsers decode it
  if (HEIC_BRANDS.has(major)) return true;
  for (let o = 16; o + 4 <= size; o += 4) if (HEIC_BRANDS.has(tag(o))) return true;
  return false;
}

let libheifPromise = null;
function loadLibheif() {
  // Lazy: the ~2 MB WebAssembly decoder is only fetched when a HEIC file the browser cannot decode arrives.
  libheifPromise ??= import('./vendor/libheif/libheif-bundle.mjs')
    .then((m) => m.default())
    .catch((e) => { libheifPromise = null; throw e; });
  return libheifPromise;
}

/** Decode the primary image of a HEIC file with libheif (WASM), entirely in the browser. libheif applies irot/imir itself. */
async function decodeHeicWasm(file) {
  const libheif = await loadLibheif();
  const images = new libheif.HeifDecoder().decode(new Uint8Array(await file.arrayBuffer()));
  if (!images || !images.length) throw new Error('empty');
  const img = images.find((i) => i.is_primary()) || images[0];
  const w = img.get_width(), h = img.get_height();
  const data = new ImageData(w, h);
  await new Promise((res, rej) => img.display(data, (d) => (d ? res() : rej(new Error('display failed')))));
  return createImageBitmap(data, { imageOrientation: 'none' });
}

const HEIC_ERROR = 'This HEIC/HEIF photo could not be decoded. Try exporting it as a JPEG, or on an iPhone set Settings > Camera > Formats > Most Compatible.';

async function decodeImage(file) {
  const heic = await isHeic(file);
  try {
    // The browser applies the HEIF rotation or the EXIF orientation itself.
    return await createImageBitmap(file, { imageOrientation: 'from-image' });
  } catch {
    if (!heic) throw new Error('This image format could not be decoded by your browser. Try a JPEG or PNG.');
  }
  // libheif already applied the HEIF irot/imir transforms, so EXIF orientation must NOT be applied again.
  try { return await decodeHeicWasm(file); } catch { throw new Error(HEIC_ERROR); }
}

/** A decoded picture as { full, work, W, H, fullW, fullH }. work is a canvas at the working size. */
export function photoOf(full) {
  const fullW = full.width, fullH = full.height;
  const s = Math.min(1, MAX_WORK / Math.max(fullW, fullH));
  const W = Math.max(1, Math.round(fullW * s)), H = Math.max(1, Math.round(fullH * s));
  const work = downscale(full, fullW, fullH, W, H);
  return { full, work, W, H, fullW, fullH };
}

/** A picture's 8-bit grey levels, scaled down to at most `max` px a side: {width, height, grey}. */
export function greyAt({ full, fullW, fullH }, max) {
  const s = Math.min(1, max / Math.max(fullW, fullH));
  const width = Math.round(fullW * s), height = Math.round(fullH * s);
  const { data } = downscale(full, fullW, fullH, width, height).getContext('2d').getImageData(0, 0, width, height);
  const grey = new Uint8Array(width * height);
  for (let i = 0; i < grey.length; i++) grey[i] = (77 * data[4 * i] + 150 * data[4 * i + 1] + 29 * data[4 * i + 2] + 128) >> 8;
  return { width, height, grey };
}

/** Load a File into photoOf's fields and exif. */
export async function loadPhoto(file) {
  const photo = photoOf(await decodeImage(file));
  return { ...photo, file, exif: await readExif(file, photo.W, photo.H) };
}
