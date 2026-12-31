//! What the metadata of a pair's two photos says about the way from one to the other.

use crate::ops::{focal_px, parse, Res};
use serde::Deserialize;
use serde_json::{json, Value};

/// Taken as a fix's error (m) where the photo does not give it.
const GPS_ERROR_M: f64 = 15.0;
/// Taken as the error (m) of a place set by hand.
const PLACED_ERROR_M: f64 = 100.0;
/// Fastest (m/s) that a small aircraft moves, and an airliner (assumed from this altitude, m).
const SLOW_MAX: f64 = 100.0;
const FAST_MAX: f64 = 300.0;
const FAST_ALT_M: f64 = 4000.0;
/// How far apart (s) two photos may be beyond the difference of their EXIF times, in whole seconds.
const TIME_STEP_S: f64 = 1.0;
const EARTH_RADIUS_M: f64 = 6_371_008.8;

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct LonLat {
    pub lon: f64,
    pub lat: f64,
}

impl LonLat {
    /// Metres east and north from here to `to`, on a flat Earth.
    fn step_to(self, to: Self) -> [f64; 2] {
        let k = EARTH_RADIUS_M.to_radians();
        [(to.lon - self.lon) * k * self.lat.to_radians().cos(), (to.lat - self.lat) * k]
    }

    /// The inverse of [`Self::step_to`].
    fn moved(self, [east, north]: [f64; 2]) -> Self {
        let k = EARTH_RADIUS_M.to_radians();
        Self {
            lon: self.lon + east / (k * self.lat.to_radians().cos()),
            lat: self.lat + north / k,
        }
    }
}

/// What a photo's metadata says about where and when it was taken.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct Shot {
    pub gps: Option<LonLat>,
    pub alt: Option<f64>,
    /// Time in seconds; only the difference between the two photos counts.
    pub taken_s: Option<f64>,
    /// The camera's model.
    pub model: Option<String>,
    /// How long before the photo its position was measured (s), and that position's error (m).
    pub gps_age_s: Option<f64>,
    pub gps_error_m: Option<f64>,
    /// "Down" in its camera axes (x right, y down, z forward).
    pub down: Option<[f64; 3]>,
}

impl Shot {
    fn fix_error_m(&self) -> f64 {
        self.gps_error_m.unwrap_or(GPS_ERROR_M)
    }
}

/// The way from the first photo to the second by their GPS.
struct Track {
    metres: f64,
    /// σ-like error (m) of that distance.
    error_m: f64,
    /// Plausible distances (m).
    range: [f64; 2],
    /// The longest way (m) in the time between, where GPS says more.
    limit: Option<f64>,
    /// East and north (m).
    step: [f64; 2],
    /// Whether the direction is more than noise.
    known: bool,
}

impl Track {
    /// `None` without both fixes.
    fn between([a, b]: &[Shot; 2]) -> Option<Self> {
        let step = a.gps?.step_to(b.gps?);
        let metres = step[0].hypot(step[1]);
        let between = a.taken_s.zip(b.taken_s).map(|(a, b)| (b - a).abs());
        // Each fix may lag by a second or more, which matters in an aircraft.
        let lag = [a, b].iter().fold(1.0, |m: f64, s| m.max(s.gps_age_s.unwrap_or(0.0).abs()));
        let moved = between.map_or(0.0, |t| metres * (lag / t.max(1e-3)).min(1.0));
        let noise = a.fix_error_m().hypot(b.fix_error_m());
        let error_m = noise + moved;
        let mut near = (metres - 2.0 * error_m).max(metres / 3.0).max(1.0);
        let mut far = metres + 2.0 * error_m;
        // One camera cannot have gone further than its carrier flies in the time between: a stale
        // fix can be a kilometre off. Two cameras' clocks say nothing.
        let mut limit = None;
        let one_camera = a.model.as_ref().is_some_and(|m| !m.is_empty()) && a.model == b.model;
        if let (true, Some(t)) = (one_camera, between) {
            let high = a.alt.unwrap_or(0.0).max(b.alt.unwrap_or(0.0)) > FAST_ALT_M;
            let most = (t + TIME_STEP_S) * if high { FAST_MAX } else { SLOW_MAX };
            limit = (most < metres).then(|| most.round());
            far = far.min(most);
            if near >= far {
                near = far / 5.0;
            }
        }
        Some(Self {
            metres,
            error_m,
            range: [near, far].map(|m| m.round().max(1.0)),
            limit,
            step,
            known: metres > 2.0 * noise,
        })
    }
}

/// The distance between two photos by their GPS, to suggest a range for a pair's solve.
/// Args: `{photos: [Shot, Shot]}`. Returns null without both fixes, else
/// `{metres, error_m, range: [min, max], limit}`; `limit`: the longest way in the time between,
/// where GPS says more, else null.
pub fn pair_track(args: &Value) -> Res<Value> {
    let shots: [Shot; 2] = parse(&args["photos"])?;
    Ok(Track::between(&shots).map_or(Value::Null, |t| {
        json!({ "metres": t.metres, "error_m": t.error_m, "range": t.range, "limit": t.limit })
    }))
}

/// Where a pair was taken, for its registration.
#[derive(Debug, PartialEq)]
pub struct Whereabouts {
    /// How far (m) the first photo's position may be off.
    pub accuracy: f64,
    /// Position of the second photo, and how far (degrees) the direction to it may be off.
    pub second: Option<(f64, f64)>,
    pub direction_accuracy: f64,
}

/// The whereabouts of a pair whose first photo is put at `start`. The way to the second photo
/// counts from there, wherever that was moved to; one that GPS cannot tell from none gives no
/// direction.
pub fn whereabouts(start: LonLat, shots: &[Shot; 2]) -> Whereabouts {
    let first = &shots[0];
    let track = Track::between(shots).filter(|t| t.known);
    Whereabouts {
        accuracy: if first.gps == Some(start) { first.fix_error_m() } else { PLACED_ERROR_M },
        second: track.as_ref().map(|t| start.moved(t.step)).map(|p| (p.lon, p.lat)),
        direction_accuracy: track.map_or(0.0, |t| (t.error_m / t.metres).atan().to_degrees()),
    }
}

/// Each photo's focal length (px, at the size given) for `pair_solve`.
/// Args: `{photos: [{width, height, hfov_deg, lens}, …]}`; `lens` as for `lens_focal`. The
/// first `hfov_deg` is the one to use, as the user may have set it; one lens then has it in both
/// photos. The second's may be null.
pub fn pair_focals(args: &Value) -> Res<Value> {
    #[derive(PartialEq, Deserialize)]
    struct Lens {
        lens_model: Option<String>,
        focal_mm: Option<f64>,
        f35: Option<f64>,
        digital_zoom: Option<f64>,
    }
    #[derive(Deserialize)]
    struct Sized {
        width: f64,
        height: f64,
        hfov_deg: Option<f64>,
        lens: Lens,
    }
    let [a, b]: [Sized; 2] = parse(&args["photos"])?;
    let first = focal_px(a.hfov_deg.ok_or("pair_focals: the first photo needs hfov_deg")?, a.width);
    let second = match b.hfov_deg {
        Some(hfov) if a.lens != b.lens => focal_px(hfov, b.width),
        _ => first * b.width.max(b.height) / a.width.max(a.height),
    };
    Ok(json!([first, second]))
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: LonLat = LonLat { lon: -152.9, lat: 57.7 };

    /// Two photos of one camera, `metres` apart to the north and `seconds` apart.
    fn shots(metres: f64, seconds: f64) -> [Shot; 2] {
        let shot = |north: f64, t: f64| Shot {
            gps: Some(START.moved([0.0, north])),
            taken_s: Some(t),
            model: Some("iPhone 13 Pro".into()),
            gps_error_m: Some(3.0),
            ..Shot::default()
        };
        [shot(0.0, 0.0), shot(metres, seconds)]
    }

    #[test]
    fn a_track_on_foot_is_known_within_its_fixes_errors() {
        let t = Track::between(&shots(200.0, 100.0)).unwrap();
        let error = 3f64.hypot(3.0) + 2.0; // a second's lag of a hundred
        assert!((t.metres - 200.0).abs() < 1e-6 && (t.error_m - error).abs() < 1e-6);
        assert_eq!((t.range, t.limit, t.known), ([188.0, 212.0], None, true));
        assert!(!Track::between(&shots(8.0, 100.0)).unwrap().known);
        let mut lost = shots(200.0, 100.0);
        lost[1].gps = None;
        assert!(Track::between(&lost).is_none());
    }

    #[test]
    fn a_camera_goes_no_further_than_its_carrier_flies() {
        let mut s = shots(1000.0, 4.0);
        let range = |s: &[Shot; 2]| Track::between(s).map(|t| (t.range, t.limit)).unwrap();
        assert_eq!(range(&s), ([492.0, 500.0], Some(500.0)));
        s[1].alt = Some(9000.0);
        assert_eq!(range(&s), ([492.0, 1500.0], None));
        // Two cameras' clocks need not agree.
        s[1].alt = None;
        s[1].model = Some("other".into());
        assert_eq!(range(&s).1, None);
    }

    #[test]
    fn the_way_to_the_second_photo_counts_from_the_start() {
        let s = shots(200.0, 100.0);
        let at_fix = whereabouts(START, &s);
        assert_eq!(at_fix.accuracy, 3.0);
        assert!((at_fix.direction_accuracy - 1.78).abs() < 0.1, "{at_fix:?}");
        let moved = LonLat { lon: START.lon + 0.01, ..START };
        let placed = whereabouts(moved, &s);
        assert_eq!(placed.accuracy, 100.0);
        let (lon, lat) = placed.second.unwrap();
        let [e, n] = moved.step_to(LonLat { lon, lat });
        assert!(e.abs() < 1e-6 && (n - 200.0).abs() < 1e-6, "{e} {n}");
        assert_eq!(whereabouts(START, &shots(8.0, 100.0)).second, None);
    }

    #[test]
    fn one_lens_has_one_focal_length_at_two_sizes() {
        let photo = |w: u32, h: u32, hfov: Value, mm: f64| {
            json!({"width": w, "height": h, "hfov_deg": hfov, "lens": {"focal_mm": mm}})
        };
        let of = |b: Value| {
            let f = pair_focals(&json!({"photos": [photo(1600, 1200, json!(90.0), 4.2), b]})).unwrap();
            [&f[0], &f[1]].map(|v| v.as_f64().unwrap().round())
        };
        // The view angle set for the first photo holds for the second, which is upright here.
        assert_eq!(of(photo(1200, 1600, json!(50.0), 4.2)), [800.0, 800.0]);
        assert_eq!(of(photo(800, 600, json!(null), 9.0)), [800.0, 400.0]);
        assert_eq!(of(photo(1600, 1200, json!(53.13), 9.0)), [800.0, 1600.0]);
    }
}
