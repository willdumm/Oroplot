//! Two photos of one scene from different places: matched features as two-frame [`Tracks`] for
//! [`ba::solve`]. Between photos minutes and hundreds of metres apart, features cannot be
//! tracked as in a clip ([`crate::track`]); these are matched by their descriptors.

use crate::ba;
use crate::track::Tracks;
use crate::{register, Log, Res};
use nalgebra::Vector3;
use openmvg_features::extraction::{AlpExtractor, AlpPreset, GrayImage, U8Descriptor};
use openmvg_features::matching::{HnswMatcher, MatchAcceptance, SquaredL2DistanceU8};
use serde::Deserialize;

/// The photos' names in the tracks and the solved model.
pub const FRAMES: [&str; 2] = ["a.png", "b.png"];
/// Longest side (px) to match photos at: the caller scales larger ones down.
pub const MATCH_SIZE: u32 = 1600;
/// Largest ratio of a match's descriptor distance to the second-best one's.
const RATIO: f64 = 0.8;
/// Fewest matches that fit one camera movement for a pair to be used. The wrong pairs of 20
/// aerial ones had 7 matches or fewer, the right ones 130 or more.
const MIN_USED: usize = 30;
/// Least share of the matches that must fit one camera movement (the right pairs: 0.92 or more).
const MIN_USED_SHARE: f64 = 0.5;

/// Least parallax (px) of the nearest tenth of the points; the right aerial pairs had 63 or more.
const MIN_PARALLAX: f64 = 8.0;

/// One photo's features.
pub struct Photo {
    width: u32,
    height: u32,
    /// Pixel positions, pixel centres at integer + 0.5.
    points: Vec<[f64; 2]>,
    descriptors: Vec<U8Descriptor>,
}

impl Photo {
    /// Finds the features of an 8-bit grey image (row-major, upright).
    pub fn new(width: usize, height: usize, grey: &[u8]) -> Res<Self> {
        if width == 0 || height == 0 || grey.len() != width * height {
            return Err(format!("{width}x{height} photo with {} bytes", grey.len()).into());
        }
        let image = GrayImage::from_fn(height, width, |r, c| f32::from(grey[r * width + c]));
        let found = AlpExtractor::with_preset(AlpPreset::Normal).extract_u8(&image)?;
        let centre = |v: f32| f64::from(v) + 0.5;
        Ok(Self {
            width: width as u32,
            height: height as u32,
            points: found
                .keypoints()
                .iter()
                .map(|k| [centre(k.x), centre(k.y)])
                .collect(),
            descriptors: found.descriptors().to_vec(),
        })
    }

    pub fn feature_count(&self) -> usize {
        self.points.len()
    }
}

/// Features of `a` and `b` (indices) that are each other's best match, and clearly so.
pub fn matches(a: &Photo, b: &Photo) -> Res<Vec<(usize, usize)>> {
    // The matcher wants two candidates per feature for the ratio test.
    if a.points.len().min(b.points.len()) < 2 {
        return Ok(Vec::new());
    }
    let rows = |p: &Photo| -> Vec<Vec<u8>> {
        p.descriptors
            .iter()
            .map(|d| d.as_array().to_vec())
            .collect()
    };
    let (rows_a, rows_b) = (rows(a), rows(b));
    let refs_a: Vec<&[u8]> = rows_a.iter().map(Vec::as_slice).collect();
    let refs_b: Vec<&[u8]> = rows_b.iter().map(Vec::as_slice).collect();
    let mut index_a: HnswMatcher<u8, SquaredL2DistanceU8> = HnswMatcher::new();
    let mut index_b: HnswMatcher<u8, SquaredL2DistanceU8> = HnswMatcher::new();
    index_a.build(&refs_a)?;
    index_b.build(&refs_b)?;
    let nearest = index_b.query_batch(&refs_a, 2)?;
    let kept = MatchAcceptance::Reciprocal.filter_squared(&nearest, RATIO as _, |back| {
        let q: Vec<&[u8]> = back.iter().map(|&i| refs_b[i]).collect();
        index_a.query_batch(&q, 2)
    })?;
    Ok(kept
        .iter()
        .map(|m| (m.query_index(), m.target_index()))
        .collect())
}

/// The matches as tracks in the pixels of `a`'s camera. The bundle adjustment has one camera,
/// so `b`'s positions are moved to where `a`'s lens and frame would have put them: the photos
/// may differ in zoom, size and orientation. `focal` (px) is each photo's at its size.
pub fn tracks(a: &Photo, b: &Photo, matches: &[(usize, usize)], focal: [f64; 2]) -> Tracks {
    let mid = |p: &Photo| [f64::from(p.width) / 2.0, f64::from(p.height) / 2.0];
    let (ca, cb, zoom) = (mid(a), mid(b), focal[0] / focal[1]);
    let obs = matches
        .iter()
        .map(|&(i, j)| {
            let (p, q) = (a.points[i], b.points[j]);
            let moved = [0, 1].map(|k| ca[k] + (q[k] - cb[k]) * zoom);
            vec![(0, p[0], p[1]), (1, moved[0], moved[1])]
        })
        .collect();
    Tracks {
        width: a.width,
        height: a.height,
        frames: FRAMES.map(String::from).to_vec(),
        obs,
    }
}

/// The two cameras and the points from tracks of [`tracks`]; `focal_px` is the first photo's.
/// The error says what is wrong with the pair, for the user.
pub fn solve(tracks: Tracks, focal_px: f64, log: Log) -> Res<ba::Solved> {
    let n = tracks.obs.len();
    if n < MIN_USED {
        return Err(format!(
            "the photos have too little in common ({n} matching features; at least {MIN_USED} are needed)"
        )
        .into());
    }
    let options = ba::Options {
        min_len: 2,
        // RANSAC can settle on a wrong movement, more often the shorter the way.
        init: "directions".into(),
        drop_foreground: false,
        ..Default::default()
    };
    let solved = ba::solve(tracks, focal_px, &options, log)
        .map_err(|e| format!("the camera's movement between the photos was not found ({e})"))?;
    let used = solved.report.tracks_used;
    let tried = used + solved.report.outliers_dropped;
    if used < MIN_USED || (used as f64) < MIN_USED_SHARE * tried as f64 {
        return Err(format!(
            "only {used} of {tried} matching features fit one camera movement between the photos"
        )
        .into());
    }
    let parallax = near_parallax(&solved);
    if parallax < MIN_PARALLAX {
        return Err(format!(
            "they were taken from nearly the same place (things in them shift by {parallax:.1} px at most)"
        )
        .into());
    }
    Ok(solved)
}

/// The shift (px) between the photos, beyond the camera's turn, that a tenth of the points
/// exceed: the parallax of the nearest ones.
fn near_parallax(s: &ba::Solved) -> f64 {
    let moved = s.poses[1].c - s.poses[0].c;
    let mut shifts: Vec<f64> = s
        .states
        .iter()
        .map(|p| {
            let from_a = Vector3::new(p.x, p.y, 1.0);
            from_a.angle(&(from_a - p.z * moved)) * s.cam.f
        })
        .collect();
    shifts.sort_by(f64::total_cmp);
    shifts[shifts.len() * 9 / 10]
}

/// Where the photos were taken, as far as is known before a registration.
#[derive(Deserialize)]
pub struct Place {
    /// Position of the first photo; `alt` (m) is a soft prior if it was taken from the air.
    pub lon: f64,
    pub lat: f64,
    pub alt: Option<f64>,
    /// How far (m) that position may be off.
    pub accuracy: f64,
    /// Position of the second photo (lon, lat), and how far (degrees) the direction to it from
    /// the first may be off.
    pub second: Option<(f64, f64)>,
    #[serde(default)]
    pub direction_accuracy: f64,
    /// Shortest and longest plausible distance between the photos (m).
    pub distance: (f64, f64),
    /// "Down" in each photo's camera axes (x right, y down, z forward).
    #[serde(default)]
    pub gravity: [Option<[f64; 3]>; 2],
    /// Height above the ground (m) of photos taken from there; `None`: from the air.
    #[serde(skip)]
    pub standing: Option<f64>,
}

/// Least σ (m) of the first position on the ground (terrain and GPS under a steep slope), and
/// from the air, where a fix is often seconds old.
const GROUND_SIGMA: f64 = 50.0;
const AIR_SIGMA: f64 = 500.0;
/// Least σ (degrees) of the direction from the first photo to the second.
const MIN_DIRECTION_SIGMA: f64 = 10.0;
/// Search radius: this many σ, within these limits (m).
const RADIUS_SIGMAS: f64 = 4.0;
const RADIUS: (f64, f64) = (500.0, 3000.0);

impl Place {
    /// The options that register a solved pair here.
    pub fn options(&self) -> register::Options {
        let ground = self.standing.is_some();
        let sigma = self
            .accuracy
            .max(if ground { GROUND_SIGMA } else { AIR_SIGMA });
        let gravity: Vec<(String, [f64; 3])> = FRAMES
            .iter()
            .zip(self.gravity)
            .filter_map(|(name, g)| Some((name.to_string(), g?)))
            .collect();
        register::Options {
            prior: (self.lon, self.lat),
            // On the ground, the terrain says more about the altitude than GPS does.
            prior_alt: self.alt.filter(|_| !ground),
            standing: self.standing,
            prior_last: self.second,
            track_sigma: self.direction_accuracy.max(MIN_DIRECTION_SIGMA),
            gps_weight: 1.5,
            gps_sigma: sigma,
            search_radius: (RADIUS_SIGMAS * sigma).clamp(RADIUS.0, RADIUS.1),
            heading_range: 180.0,
            // The search bounds the path's length by speed x time.
            duration: 1.0,
            speed: self.distance,
            fft: !gravity.is_empty(),
            gravity,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Rotation3;

    fn photo(width: u32, height: u32, points: Vec<[f64; 2]>) -> Photo {
        Photo {
            width,
            height,
            points,
            descriptors: Vec::new(),
        }
    }

    /// The `i`th of a fixed series of random numbers in 0..1 (SplitMix64).
    fn random(i: u64) -> f64 {
        let mut z = 0x5a17_c3e9_08d4_b26f_u64.wrapping_add(i.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    }

    /// Points 300 to 3300 m ahead, and their pixels in a landscape photo and in a portrait one
    /// with another lens, `move_m` to the right and turned by 6°.
    fn scene(move_m: f64) -> (Photo, Photo, [f64; 2], Vec<(usize, usize)>) {
        let focal = [1200.0, 2100.0];
        let turn = Rotation3::from_axis_angle(&Vector3::y_axis(), 6f64.to_radians());
        let hash = |i: u64, k: u64| random(i * 3 + k) - 0.5;
        let (mut a, mut b) = (Vec::new(), Vec::new());
        for i in 0..200 {
            let z = 1800.0 + 3000.0 * hash(i, 0);
            let p = Vector3::new(0.5 * z * hash(i, 1), 0.5 * z * hash(i, 2), z);
            let q = turn * (p - Vector3::new(move_m, 0.0, 0.0));
            a.push([800.0 + focal[0] * p.x / p.z, 600.0 + focal[0] * p.y / p.z]);
            b.push([600.0 + focal[1] * q.x / q.z, 800.0 + focal[1] * q.y / q.z]);
        }
        let m = (0..200).map(|i| (i, i)).collect();
        (photo(1600, 1200, a), photo(1200, 1600, b), focal, m)
    }

    #[test]
    fn photos_with_different_lenses_and_orientations_solve() {
        let (a, b, focal, m) = scene(100.0);
        let s = solve(tracks(&a, &b, &m, focal), focal[0], &|_| ()).unwrap();
        assert_eq!(s.report.tracks_used, 200);
        assert!(s.report.rms_px < 0.01, "rms {}", s.report.rms_px);
        let c = s.poses[1].c - s.poses[0].c;
        assert!((c - Vector3::x()).norm() < 1e-3, "moved by {c}");
        let turned = Rotation3::from_matrix_unchecked(s.poses[1].r).angle();
        assert!((turned.to_degrees() - 6.0).abs() < 0.01, "{turned}");
    }

    #[test]
    fn photos_from_one_place_are_refused() {
        let (a, mut b, focal, m) = scene(0.0);
        for (i, p) in b.points.iter_mut().enumerate() {
            p[0] += random(9000 + 2 * i as u64) - 0.5;
            p[1] += random(9001 + 2 * i as u64) - 0.5;
        }
        let e = solve(tracks(&a, &b, &m, focal), focal[0], &|_| ()).err();
        let e = e.expect("an error").to_string();
        assert!(e.contains("nearly the same place"), "{e}");
    }

    #[test]
    fn unrelated_photos_are_refused() {
        let (a, b, focal, m) = scene(100.0);
        let few = solve(tracks(&a, &b, &m[..12], focal), focal[0], &|_| ()).err();
        let few = few.expect("an error").to_string();
        assert!(few.contains("too little in common (12"), "{few}");
        // Matches at random.
        let wrong: Vec<_> = m.iter().map(|&(i, _)| (i, (i * 73 + 41) % 200)).collect();
        let wrong = solve(tracks(&a, &b, &wrong, focal), focal[0], &|_| ()).err();
        let wrong = wrong.expect("an error").to_string();
        assert!(wrong.contains("camera"), "{wrong}");
    }

    /// Overlapping grey boxes, moved by (`dx`, `dy`).
    fn boxes(width: usize, height: usize, dx: f64, dy: f64) -> Vec<u8> {
        let mut z = vec![110u8; width * height];
        for i in 0..1500u64 {
            let h = |k: u64| random(i * 5 + k);
            let (x, y) = (h(0) * width as f64 + dx, h(1) * height as f64 + dy);
            let (w, t) = (8.0 + 40.0 * h(2), 8.0 + 40.0 * h(3));
            for r in (y.max(0.0) as usize)..((y + t).min(height as f64) as usize) {
                for c in (x.max(0.0) as usize)..((x + w).min(width as f64) as usize) {
                    z[r * width + c] = (255.0 * h(4)) as u8;
                }
            }
        }
        z
    }

    #[test]
    fn a_moved_picture_is_matched_to_itself() {
        let (w, h) = (960, 720);
        let a = Photo::new(w, h, &boxes(w, h, 0.0, 0.0)).unwrap();
        let b = Photo::new(w, h, &boxes(w, h, 17.0, -9.0)).unwrap();
        let m = matches(&a, &b).unwrap();
        println!(
            "{} and {} features, {} matches",
            a.points.len(),
            b.points.len(),
            m.len()
        );
        assert!(m.len() > 50, "{} matches", m.len());
        let good = m.iter().filter(|&&(i, j)| {
            let (p, q) = (a.points[i], b.points[j]);
            (q[0] - p[0] - 17.0).hypot(q[1] - p[1] + 9.0) < 1.0
        });
        assert!(good.count() * 10 >= m.len() * 9);
        let blank = Photo::new(w, h, &vec![128; w * h]).unwrap();
        assert!(matches(&a, &blank).unwrap().is_empty());
        assert!(Photo::new(w, h, &[0; 10]).is_err());
    }
}
