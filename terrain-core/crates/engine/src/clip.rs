//! Structure from motion on a video clip: its frames go in one at a time, and the camera of
//! its middle frame comes out, registered to the terrain.

use crate::ops::Res;
use crate::placing::{Placing, Scale};
use crate::shots::LonLat;
use serde::Deserialize;
use serde_json::Value;
use sfm_core::ba;
use sfm_core::register::{self, Model};
use sfm_core::track::{self, Pyramid, Tracker, Tracks};
use std::sync::Arc;
use terrain::Terrain;

fn frame_name(k: usize) -> String {
    format!("f{k:04}.png")
}

/// A clip on its way through tracking, bundle adjustment and registration.
#[derive(Default)]
pub struct Clip {
    options: track::Options,
    tracker: Option<Tracker>,
    frames: usize,
    size: (u32, u32),
    /// The finished tracks, from the first solve on.
    tracks: Option<Tracks>,
    model: Option<Model>,
    placing: Placing,
}

/// Arguments of [`Clip::register`].
#[derive(Deserialize)]
struct RegisterArgs {
    /// Where the clip is taken to be from; `alt` is a soft prior.
    lon: f64,
    lat: f64,
    alt: Option<f64>,
    /// The clip's own GPS position, and how long before it that was measured (s).
    gps: Option<LonLat>,
    gps_age_s: Option<f64>,
    /// Farthest the camera may be from the position (m); `None` or 0: the engine's default.
    radius: Option<f64>,
    /// Time between the first and last frame (s).
    duration: f64,
    /// Slowest and fastest plausible speed (m/s).
    speed: (f64, f64),
    /// "Down" in the middle frame's camera axes (x right, y down, z forward).
    gravity: Option<[f64; 3]>,
}

/// Longest age (s) of a GPS fix to allow for.
const MAX_GPS_AGE_S: f64 = 60.0;
/// The position's σ is at least the radius over this, as for a photo pair.
const RADIUS_SIGMAS: f64 = 4.0;

impl RegisterArgs {
    /// The options that register a clip whose solved frame is `middle`.
    fn options(&self, middle: &str) -> register::Options {
        let default = register::Options::default();
        let radius = self.radius.filter(|r| *r > 0.0);
        let search_radius = radius.unwrap_or(default.search_radius);
        // The fix's age counts only while the start is still the fix.
        let at_fix = self.gps == Some(LonLat { lon: self.lon, lat: self.lat });
        let gps_age = self.gps_age_s.filter(|_| at_fix).map_or(0.0, f64::abs);
        register::Options {
            prior: (self.lon, self.lat),
            prior_alt: self.alt,
            gps_weight: 1.5,
            gps_sigma: radius
                .map_or(0.0, |r| r / RADIUS_SIGMAS)
                .max(default.gps_sigma),
            gps_age: gps_age.min(MAX_GPS_AGE_S),
            search_radius,
            heading_range: 180.0,
            duration: self.duration,
            speed: self.speed,
            fft: self.gravity.is_some(),
            gravity: self
                .gravity
                .map(|g| (middle.to_string(), g))
                .into_iter()
                .collect(),
            ..default
        }
    }
}

impl Clip {
    /// Tracks features from the last frame into this one (8-bit grey, row-major). Returns the
    /// number of frames so far.
    pub fn push_frame(&mut self, width: usize, height: usize, grey: &[u8]) -> Res<usize> {
        let next =
            Pyramid::new(width, height, grey, self.options.levels).map_err(|e| e.to_string())?;
        self.tracker
            .get_or_insert_with(|| Tracker::new(self.options.clone()))
            .push(self.frames, next)
            .map_err(|e| e.to_string())?;
        self.frames += 1;
        self.size = (width as u32, height as u32);
        Ok(self.frames)
    }

    /// Camera poses and points from the frames, for the focal length `focal_px` at their size.
    /// Ends the clip; it can be solved again for another focal length.
    pub fn solve(&mut self, focal_px: f64) -> Res<Value> {
        if let Some(tracker) = self.tracker.take() {
            let names = (0..self.frames).map(frame_name).collect();
            self.tracks = Some(tracker.finish(names).map_err(|e| e.to_string())?);
        }
        let tracks = self.tracks.clone().ok_or("the clip has no frames")?;
        let solved = ba::solve(tracks, focal_px, &ba::Options::default(), &|_| ())
            .map_err(|e| e.to_string())?;
        self.model = Some(register::parse_model(&solved.model).map_err(|e| e.to_string())?);
        self.placing = Placing::default();
        serde_json::to_value(&solved.report).map_err(|e| e.to_string())
    }

    /// Forgets a registration that lacked terrain: its grids come from the terrain it had.
    pub fn terrain_changed(&mut self) {
        self.placing = Placing::default();
    }

    /// One attempt to register the solved clip to `terrain`; `missing` says whether the
    /// attempt has lacked tiles. If it has, the caller loads them and tries again.
    pub fn register(
        &mut self,
        terrain: &Arc<Terrain>,
        args: &Value,
        missing: &(dyn Fn() -> bool + Sync),
    ) -> Res<Value> {
        let model = self.model.as_ref().ok_or("the clip is not solved")?;
        let a: RegisterArgs =
            serde_json::from_value(args.clone()).map_err(|e| format!("bad arguments: {e}"))?;
        let middle = frame_name(self.frames / 2);
        let options = a.options(&middle);
        let scale = Scale {
            key: "speed_m_s",
            range: a.speed,
            cost_max: f64::INFINITY,
        };
        let key = args.to_string();
        self.placing.run(model, terrain, options, &middle, &key, scale, missing)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn options(extra: Value) -> register::Options {
        let mut args = json!({"lon": 8.0, "lat": 46.0, "duration": 3.0, "speed": [35.0, 75.0]});
        args.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        serde_json::from_value::<RegisterArgs>(args)
            .unwrap()
            .options("f")
    }

    #[test]
    fn the_radius_sets_the_search_and_a_wide_one_loosens_the_prior() {
        let default = register::Options::default();
        for (radius, search, sigma) in [
            (json!(null), default.search_radius, default.gps_sigma),
            (json!(0), default.search_radius, default.gps_sigma),
            (json!(250.0), 250.0, default.gps_sigma),
            (json!(5000.0), 5000.0, 1250.0),
        ] {
            let o = options(json!({"radius": radius}));
            assert_eq!((o.search_radius, o.gps_sigma), (search, sigma));
        }
    }

    #[test]
    fn the_fixs_age_counts_only_at_the_fix() {
        let age = |lat: f64, age: Value| options(json!({"gps": {"lon": 8.0, "lat": lat}, "gps_age_s": age})).gps_age;
        assert_eq!(age(46.0, json!(-4.5)), 4.5);
        assert_eq!(age(46.0, json!(400.0)), 60.0);
        assert_eq!(age(46.0, json!(null)), 0.0);
        assert_eq!(age(46.001, json!(4.5)), 0.0);
    }
}
