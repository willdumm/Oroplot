//! Structure from motion on a video clip: its frames go in one at a time, and the camera of
//! its middle frame comes out, registered to the terrain.

use crate::ops::Res;
use crate::placing::Placing;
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
    /// GPS position; `alt` is a soft prior.
    lon: f64,
    lat: f64,
    alt: Option<f64>,
    /// Age of the GPS fix at the first frame (s).
    #[serde(default)]
    gps_age: f64,
    /// Time between the first and last frame (s).
    duration: f64,
    /// Slowest and fastest plausible speed (m/s).
    speed: (f64, f64),
    /// "Down" in the middle frame's camera axes (x right, y down, z forward).
    gravity: Option<[f64; 3]>,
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
        let options = register::Options {
            prior: (a.lon, a.lat),
            prior_alt: a.alt,
            gps_weight: 1.5,
            gps_age: a.gps_age,
            heading_range: 180.0,
            duration: a.duration,
            speed: a.speed,
            fft: a.gravity.is_some(),
            gravity: a.gravity.map(|g| (middle.clone(), g)).into_iter().collect(),
            ..Default::default()
        };
        self.placing
            .run(model, terrain, options, &middle, &args.to_string(), missing)
    }
}
