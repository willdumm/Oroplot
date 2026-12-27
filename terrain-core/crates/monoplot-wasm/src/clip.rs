//! Structure from motion on a video clip: its frames go in one at a time, and the camera of
//! its middle frame comes out, registered to the terrain.

use crate::ops::{CameraJson, Res};
use serde::Deserialize;
use serde_json::{json, Value};
use sfm_core::ba;
use sfm_core::register::{self, Model, Resume, Step};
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
    /// The search of a registration that lacked terrain, with its arguments.
    resume: Option<(String, Resume)>,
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
        self.resume = None;
        serde_json::to_value(&solved.report).map_err(|e| e.to_string())
    }

    /// Forgets a registration that lacked terrain: its grids come from the terrain it had.
    pub fn terrain_changed(&mut self) {
        self.resume = None;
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
        let key = args.to_string();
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
            frames: vec![middle.clone()],
            fft: a.gravity.is_some(),
            gravity: a.gravity.map(|g| (middle.clone(), g)).into_iter().collect(),
            ..Default::default()
        };
        let resume = self
            .resume
            .take()
            .filter(|(k, _)| *k == key)
            .map(|(_, r)| r);
        let step = register::run_step(
            model,
            terrain,
            options,
            Vec::new(),
            None,
            resume,
            Some(missing),
            &|_| (),
        )
        .map_err(|e| e.to_string())?;
        let out = match step {
            Step::Done(out) => out,
            Step::Wait(r) => {
                self.resume = r.map(|r| (key, r));
                return Err("terrain tiles are missing".into());
            }
        };
        let file = |name: &str| -> Res<&str> {
            let f = out.files.iter().find(|f| f.0 == name);
            Ok(&f.ok_or_else(|| format!("no {name}"))?.1)
        };
        let stem = middle.trim_end_matches(".png");
        let cam: Value = serde_json::from_str(file(&format!("camera-{stem}.json"))?)
            .map_err(|e| e.to_string())?;
        let num = |a: &str, b: &str| {
            cam[a][b]
                .as_f64()
                .ok_or_else(|| format!("camera: no {a}.{b}"))
        };
        let (width, height) = self.size;
        let camera = CameraJson {
            lon: num("position", "lon")?,
            lat: num("position", "lat")?,
            alt: Some(num("position", "alt")?),
            yaw: Some(num("orientation", "yaw")?),
            pitch: Some(num("orientation", "pitch")?),
            roll: Some(num("orientation", "roll")?),
            hfov_deg: 2.0
                * (width as f64 / 2.0 / num("intrinsics", "fx")?)
                    .atan()
                    .to_degrees(),
            width,
            height,
        };
        let report: Value =
            serde_json::from_str(file("register.json")?).map_err(|e| e.to_string())?;
        let solutions: Vec<Value> = report["solutions"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|s| {
                json!({
                    "cost": s["result"]["cost"],
                    "yaw": s["result"]["yaw"],
                    "speed_m_s": s["speed_m_s"],
                    "offset_from_prior_m": s["offset_from_prior_m"],
                })
            })
            .collect();
        Ok(json!({ "camera": camera, "solutions": solutions }))
    }
}
