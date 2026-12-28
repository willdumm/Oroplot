// What two photos' EXIF says about the way from one to the other.
import { enOffset } from './posecontrol.js';

/** Taken as a fix's error (m) where the photo does not give it. */
const GPS_ERROR = 15;
/** Fastest (m/s) that a small aircraft moves, and an airliner (assumed from this altitude, m). */
const SLOW_MAX = 100, FAST_MAX = 300, FAST_ALT = 4000;
/** How far apart (s) two photos may be beyond the difference of their EXIF times, in whole seconds. */
const TIME_STEP = 1;

export const fixError = (extras) => extras.gpsError ?? GPS_ERROR;

/**
 * The way from the first photo to the second by their GPS: {metres, error (σ-like, m), range
 * (plausible distances, m), limit (the longest way, m, in the time between, where GPS says more; else null), step ([east, north], m), known (whether the direction is more than
 * noise)}; null without both fixes. `exif` and `extras` are of both photos (readExif,
 * readStillExtras).
 */
export function gpsTrack([a, b], extras) {
  if (!a.gps || !b.gps) return null;
  const step = enOffset(a.gps.lon, a.gps.lat, b.gps.lon, b.gps.lat), metres = Math.hypot(...step);
  const between = a.date && b.date ? Math.abs(b.date - a.date) / 1000 : Infinity;
  // Each fix may lag by a second or more, which matters in an aircraft.
  const lag = Math.max(1, ...extras.map((x) => Math.abs(x.gpsAge ?? 0)));
  const moved = Number.isFinite(between) ? metres * Math.min(1, lag / Math.max(between, 1e-3)) : 0;
  const noise = Math.hypot(...extras.map(fixError)), error = noise + moved;
  let near = Math.max(metres - 2 * error, metres / 3, 1), far = metres + 2 * error;
  // One camera cannot have gone further than its carrier flies in the time between: a stale
  // fix can be a kilometre off. Two cameras' clocks say nothing.
  let limit = null;
  if (a.model && a.model === b.model) {
    const most = (between + TIME_STEP) * (Math.max(a.alt ?? 0, b.alt ?? 0) > FAST_ALT ? FAST_MAX : SLOW_MAX);
    if (most < metres) limit = Math.round(most);
    far = Math.min(far, most);
    if (near >= far) near = far / 5;
  }
  return { metres, error, range: [near, far].map((m) => Math.max(1, Math.round(m))), limit, step, known: metres > 2 * noise };
}
