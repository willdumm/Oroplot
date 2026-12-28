// Video clips (Live Photo .mov, .mp4) for the clip solve: a small demuxer and frame-exact
// decoding with WebCodecs. A <video> element can neither step through frames reliably nor
// tell their times.
import { parse } from './vendor/exifr/full.esm.mjs';

/** Most frames read; a Live Photo has about 90. */
const MAX_FRAMES = 300;
/** Decoded frames held at once: hardware decoders stop when theirs are not released. */
const MAX_HELD = 6;

export const isClip = (file) => /^video\//.test(file.type) || /\.(mov|mp4|m4v)$/i.test(file.name);

// ---------- container ----------
const tag = (v, o) => String.fromCharCode(v.getUint8(o), v.getUint8(o + 1), v.getUint8(o + 2), v.getUint8(o + 3));

/** The boxes in [from, to) of a DataView, as {type, view} (the view covers the payload). */
function boxes(v, from = 0, to = v.byteLength) {
  const out = [];
  for (let o = from; o + 8 <= to;) {
    let size = v.getUint32(o), head = 8;
    if (size === 1 && o + 16 <= to) { size = Number(v.getBigUint64(o + 8)); head = 16; }
    if (size === 0) size = to - o;
    if (size < head || o + size > to) break;
    out.push({ type: tag(v, o + 4), view: new DataView(v.buffer, v.byteOffset + o + head, size - head) });
    o += size;
  }
  return out;
}
const find = (v, ...path) => path.reduce((w, t) => w && boxes(w).find((b) => b.type === t)?.view, v);

/** The movie box's payload, wherever it sits in the file. */
async function readMoov(file) {
  for (let o = 0; o + 8 <= file.size;) {
    const h = new DataView(await file.slice(o, o + 16).arrayBuffer());
    let size = h.getUint32(0), head = 8;
    if (size === 1 && h.byteLength === 16) { size = Number(h.getBigUint64(8)); head = 16; }
    if (size === 0) size = file.size - o;
    if (size < head) break;
    if (tag(h, 4) === 'moov') return new DataView(await file.slice(o + head, o + size).arrayBuffer());
    o += size;
  }
  throw new Error('This file is not a QuickTime or MP4 video.');
}

/** Clockwise turn (degrees) that shows the track's frames upright, from its header's matrix. */
function rotationOf(tkhd) {
  const o = tkhd.getUint8(0) === 1 ? 52 : 40;
  const [a, b] = [tkhd.getInt32(o), tkhd.getInt32(o + 4)];
  return ((Math.round(Math.atan2(b, a) / (Math.PI / 2)) + 4) % 4) * 90;
}

const hex2 = (n) => n.toString(16).padStart(2, '0');

/** WebCodecs codec string and decoder description from the sample entry, or null if unsupported. */
function codecOf(type, entry) {
  const box = (t) => boxes(entry, 78).find((b) => b.type === t)?.view;
  const bytes = (v) => new Uint8Array(v.buffer, v.byteOffset, v.byteLength).slice();
  if (type === 'avc1' || type === 'avc3') {
    const c = box('avcC');
    return c && { name: 'H.264', codec: `${type}.${[1, 2, 3].map((i) => hex2(c.getUint8(i))).join('')}`, description: bytes(c) };
  }
  if (type === 'hvc1' || type === 'hev1') {
    const c = box('hvcC');
    if (!c) return null;
    const p = c.getUint8(1);
    let compat = 0; // the flags in reverse bit order
    for (let i = 0; i < 32; i++) compat = ((compat << 1) | ((c.getUint32(2) >>> i) & 1)) >>> 0;
    const constraints = [6, 7, 8, 9, 10, 11].map((i) => c.getUint8(i));
    while (constraints.at(-1) === 0) constraints.pop();
    const codec = [type, ['', 'A', 'B', 'C'][p >> 6] + (p & 31), compat.toString(16).toUpperCase(),
      (p & 32 ? 'H' : 'L') + c.getUint8(12), ...constraints.map((x) => x.toString(16).toUpperCase())].join('.');
    return { name: 'HEVC', codec, description: bytes(c) };
  }
  if (type === 'vp09') {
    const c = box('vpcC');
    const dec2 = (n) => String(n).padStart(2, '0');
    return c && { name: 'VP9', codec: `vp09.${dec2(c.getUint8(4))}.${dec2(c.getUint8(5))}.${dec2(c.getUint8(6) >> 4)}` };
  }
  return null;
}

/** File offset, size, time (s) and key flag of each sample, in decoding order. */
function samplesOf(stbl, timescale) {
  const need = (t) => { const v = find(stbl, t); if (!v) throw new Error(`The video has no ${t} table.`); return v; };
  const stsz = need('stsz'), n = stsz.getUint32(8), fixed = stsz.getUint32(4);
  const samples = Array.from({ length: n }, (_, i) => ({ size: fixed || stsz.getUint32(12 + 4 * i), key: true }));
  const runs = (v, set) => {
    let i = 0;
    for (let r = 0; r < v.getUint32(4); r++) for (let k = v.getUint32(8 + 8 * r); k > 0 && i < n; k--) set(samples[i++], 12 + 8 * r);
  };
  const stts = need('stts'), ctts = find(stbl, 'ctts'), stss = find(stbl, 'stss');
  let t = 0;
  runs(stts, (s, o) => { s.time = t; t += stts.getUint32(o); });
  if (ctts) runs(ctts, (s, o) => { s.time += ctts.getInt32(o); });
  for (const s of samples) s.time /= timescale;
  if (stss) {
    for (const s of samples) s.key = false;
    for (let i = 0; i < stss.getUint32(4); i++) { const s = samples[stss.getUint32(8 + 4 * i) - 1]; if (s) s.key = true; }
  }
  const stsc = need('stsc'), co64 = find(stbl, 'co64'), co = co64 ?? need('stco');
  const chunks = co.getUint32(4), entries = stsc.getUint32(4);
  for (let c = 0, e = 0, i = 0; c < chunks; c++) {
    while (e + 1 < entries && stsc.getUint32(8 + 12 * (e + 1)) <= c + 1) e++;
    let o = co64 ? Number(co.getBigUint64(8 + 8 * c)) : co.getUint32(8 + 4 * c);
    for (let k = stsc.getUint32(12 + 12 * e); k > 0 && i < n; k--, i++) { samples[i].offset = o; o += samples[i].size; }
  }
  return samples;
}

/** GPS position (ISO 6709) from the metadata: {lat, lon, alt}, or null. */
function locationOf(moov) {
  const text = (v, o) => new TextDecoder().decode(new Uint8Array(v.buffer, v.byteOffset + o, v.byteLength - o));
  const udta = find(moov, 'udta');
  // Apple's keyed metadata: in moov, or (as an MP4 full box, with a version first) in udta.
  const keyed = (meta) => {
    if (!meta) return null;
    const all = boxes(meta, meta.byteLength > 8 && tag(meta, 4) === 'hdlr' ? 0 : 4);
    const [keys, ilst] = ['keys', 'ilst'].map((t) => all.find((b) => b.type === t)?.view);
    const k = keys && ilst ? boxes(keys, 8).findIndex((b) => text(b.view, 0) === 'com.apple.quicktime.location.ISO6709') : -1;
    // An item's type is its key's 1-based index.
    const item = k >= 0 && boxes(ilst).find((b) => [...b.type].reduce((n, c) => n * 256 + c.charCodeAt(0), 0) === k + 1);
    const data = item && find(item.view, 'data');
    return data ? text(data, 8) : null;
  };
  const xyz = find(udta, '\u00a9xyz'); // as Android phones write it
  const at = keyed(find(moov, 'meta')) ?? keyed(find(udta, 'meta')) ?? (xyz ? text(xyz, 4) : '');
  const m = /^([+-]\d+(?:\.\d+)?)([+-]\d+(?:\.\d+)?)([+-]\d+(?:\.\d+)?)?/.exec(at);
  return m ? { lat: +m[1], lon: +m[2], alt: m[3] === undefined ? null : +m[3] } : null;
}

/** Reads a clip's video track: {file, codec, width, height, rotation, samples, duration, gps}. */
export async function openClip(file) {
  const moov = await readMoov(file);
  const trak = boxes(moov).filter((b) => b.type === 'trak').map((b) => b.view)
    .find((t) => { const h = find(t, 'mdia', 'hdlr'); return h && tag(h, 8) === 'vide'; });
  if (!trak) throw new Error('This file has no video track.');
  const mdhd = find(trak, 'mdia', 'mdhd'), stbl = find(trak, 'mdia', 'minf', 'stbl');
  const entry = boxes(find(stbl, 'stsd'), 8)[0];
  const samples = samplesOf(stbl, mdhd.getUint32(mdhd.getUint8(0) === 1 ? 20 : 12));
  if (samples.length < 10) throw new Error('This video is too short to solve.');
  if (samples.length > MAX_FRAMES) throw new Error(`This video has ${samples.length} frames; the clip solve takes at most ${MAX_FRAMES}. Trim it to a few seconds.`);
  const times = samples.map((s) => s.time);
  return {
    file, samples, codec: codecOf(entry.type, entry.view), format: entry.type,
    width: entry.view.getUint16(24), height: entry.view.getUint16(26),
    rotation: rotationOf(find(trak, 'tkhd')),
    duration: Math.max(...times) - Math.min(...times),
    gps: locationOf(moov),
  };
}

// ---------- frames ----------
/** The decoder configuration for a clip; throws a message for the user if the browser has none. */
async function decoderConfig(clip) {
  if (!clip.codec) throw new Error(`This video's format (${clip.format}) is not supported. Use an H.264 or HEVC clip.`);
  if (!globalThis.VideoDecoder) throw new Error('This browser cannot read video frames (it has no WebCodecs). Use a current Safari, Chrome, Edge or Firefox.');
  const { name, codec, description } = clip.codec;
  const config = { codec, description, codedWidth: clip.width, codedHeight: clip.height };
  if ((await VideoDecoder.isConfigSupported(config).catch(() => null))?.supported) return config;
  throw new Error(name === 'HEVC'
    ? 'This clip is HEVC video, which this browser cannot decode here. Open it in Safari, or in Chrome or Edge on a computer with an HEVC hardware decoder, or convert it to H.264 first.'
    : `This browser cannot decode this clip's ${name} video (${codec}).`);
}

/** An 8-bit grey image turned clockwise by `rotation` degrees: {width, height, grey}. */
export function turnGrey(grey, width, height, rotation) {
  if (!rotation) return { width, height, grey };
  const [w, h] = rotation === 180 ? [width, height] : [height, width];
  const out = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      const [sx, sy] = rotation === 90 ? [y, height - 1 - x] : rotation === 180 ? [width - 1 - x, height - 1 - y] : [width - 1 - y, x];
      out[y * w + x] = grey[sy * width + sx];
    }
  }
  return { width: w, height: h, grey: out };
}

/** The luma plane of a VideoFrame, tightly packed. */
async function greyOf(frame) {
  const { width, height } = frame.visibleRect;
  const out = new Uint8Array(width * height);
  if (/^(I420A?|I422A?|I444A?|NV12)$/.test(frame.format ?? '')) {
    const buf = new Uint8Array(frame.allocationSize());
    const [{ offset, stride }] = await frame.copyTo(buf);
    for (let y = 0; y < height; y++) out.set(buf.subarray(offset + y * stride, offset + y * stride + width), y * width);
  } else { // an opaque or 10-bit frame: through a canvas
    const g = new OffscreenCanvas(width, height).getContext('2d', { willReadFrequently: true });
    g.drawImage(frame, 0, 0, width, height);
    const { data } = g.getImageData(0, 0, width, height);
    for (let i = 0; i < out.length; i++) out[i] = (77 * data[4 * i] + 150 * data[4 * i + 1] + 29 * data[4 * i + 2] + 128) >> 8;
  }
  return { width, height, grey: out };
}

/** The frame drawn upright on a new canvas. */
function pictureOf(frame, rotation) {
  const { width, height } = frame.visibleRect, side = rotation % 180 !== 0;
  const c = document.createElement('canvas');
  c.width = side ? height : width; c.height = side ? width : height;
  const g = c.getContext('2d');
  g.translate(c.width / 2, c.height / 2); g.rotate((rotation * Math.PI) / 180);
  g.drawImage(frame, -width / 2, -height / 2, width, height);
  return c;
}

/**
 * Decodes the clip in display order. `onFrame({index, width, height, grey})` is awaited for
 * each upright frame; `onPicture(canvas)` gets the middle one, the frame that is solved.
 * Either may throw to stop.
 */
export async function decodeClip(clip, { onFrame, onPicture }) {
  const config = await decoderConfig(clip);
  let held = 0, index = 0, failed = null, chain = Promise.resolve(), wake = () => {};
  const middle = clip.samples.length >> 1;
  const fail = (e) => { failed ??= e; wake(); };
  const take = async (frame) => {
    try {
      if (failed) return;
      const i = index++;
      if (i === middle) await onPicture(pictureOf(frame, clip.rotation));
      const { width, height, grey } = await greyOf(frame);
      frame.close(); // before the wait below, so that the decoder can go on
      await onFrame({ index: i, ...turnGrey(grey, width, height, clip.rotation) });
    } catch (e) { fail(e); } finally { frame.close(); held--; wake(); }
  };
  const decoder = new VideoDecoder({
    output: (frame) => { held++; chain = chain.then(() => take(frame)); },
    error: (e) => fail(new Error(`The clip could not be decoded: ${e.message}`)),
  });
  try {
    decoder.configure(config);
    for (const s of clip.samples) {
      while (!failed && decoder.decodeQueueSize + held >= MAX_HELD) {
        await new Promise((r) => { wake = r; decoder.addEventListener('dequeue', r, { once: true }); });
      }
      if (failed) break;
      const data = await clip.file.slice(s.offset, s.offset + s.size).arrayBuffer();
      if (failed) break;
      decoder.decode(new EncodedVideoChunk({ type: s.key ? 'key' : 'delta', timestamp: Math.round(s.time * 1e6), data }));
    }
    if (!failed) await decoder.flush().catch(fail);
    await chain;
  } finally { if (decoder.state !== 'closed') decoder.close(); }
  if (failed) throw failed;
  if (index !== clip.samples.length) throw new Error(`Only ${index} of the clip's ${clip.samples.length} frames could be decoded.`);
}

// ---------- the still's metadata ----------
/** Acceleration vector (g; device axes) from an Apple maker note, or null. */
export function appleAcceleration(note) {
  const v = new DataView(note.buffer, note.byteOffset, note.byteLength);
  if (v.byteLength < 16 || tag(v, 0) !== 'Appl') return null;
  const little = tag(v, 12).startsWith('II');
  for (let i = 0, n = v.getUint16(14, little); i < n && 28 + 12 * i <= v.byteLength; i++) {
    const o = 16 + 12 * i;
    if (v.getUint16(o, little) !== 8 || v.getUint16(o + 2, little) !== 10 || v.getUint32(o + 4, little) !== 3) continue;
    const at = v.getUint32(o + 8, little);
    if (at + 24 > v.byteLength) return null;
    const a = [0, 8, 16].map((d) => v.getInt32(at + d, little) / v.getInt32(at + d + 4, little));
    return a.every(Number.isFinite) ? a : null;
  }
  return null;
}

/**
 * "Down" in the camera axes (x right, y down, z forward) of an upright image from the phone's
 * acceleration vector (x right, y to the top, z out of the screen). Of the four ways to hold
 * the phone, the one with gravity most nearly down the image is the one it was shown in.
 */
export function cameraDown([ax, ay, az], width, height) {
  const turns = [[-ay, -ax], [ax, -ay], [ay, ax], [-ax, ay]]; // landscape, portrait, and both upside down
  const best = turns.reduce((b, t, i) => (t[1] > turns[b][1] ? i : b), 0);
  if ((best % 2 === 0) !== width > height) return null; // not the way the image is stored
  return [...turns[best], -az];
}

/** Seconds since the epoch of EXIF's "YYYY:MM:DD HH:MM:SS" with a zone like "-08:00". */
const exifTime = (s, zone) => Date.parse(`${s.slice(0, 10).replace(/:/g, '-')}T${s.slice(11, 19)}${zone}`) / 1000;

/** What solves from motion take from a photo besides the usual EXIF: {down, gpsAge (s), gpsError (m)} (each may be null). */
export async function readStillExtras(file, width, height) {
  const t = await parse(file, { tiff: true, exif: true, gps: true, makerNote: true, reviveValues: false, translateValues: false, mergeOutput: true }).catch(() => null) ?? {};
  const a = t.makerNote instanceof Uint8Array ? appleAcceleration(t.makerNote) : null;
  let gpsAge = null;
  if (t.DateTimeOriginal && t.OffsetTimeOriginal && t.GPSDateStamp && t.GPSTimeStamp) {
    const shot = exifTime(t.DateTimeOriginal, t.OffsetTimeOriginal) + Number(`0.${t.SubSecTimeOriginal ?? 0}`);
    const [h, m, s] = Array.from(typeof t.GPSTimeStamp === 'string' ? t.GPSTimeStamp.split(':') : t.GPSTimeStamp, Number);
    const age = shot - (exifTime(`${t.GPSDateStamp} 00:00:00`, 'Z') + 3600 * h + 60 * m + s);
    if (Number.isFinite(age)) gpsAge = age;
  }
  const gpsError = Number.isFinite(t.GPSHPositioningError) ? t.GPSHPositioningError : null;
  return { down: a && cameraDown(a, width, height), gpsAge, gpsError };
}
