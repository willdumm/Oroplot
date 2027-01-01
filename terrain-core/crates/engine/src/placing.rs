//! The last step of a solve from motion: its camera model placed on the terrain.

use crate::ops::{CameraJson, Res};
use crate::verdict;
use serde_json::{json, Value};
use sfm_core::register::{self, Model, Resume, Step};
use std::sync::Arc;
use terrain::Terrain;

/// What sets a scene's scale: a number of the solutions, plausible within a range.
pub struct Scale {
    pub key: &'static str,
    pub range: (f64, f64),
    /// Highest cost of a solution to trust.
    pub cost_max: f64,
}

/// Placing a solved model, over the attempts it takes while terrain arrives.
#[derive(Default)]
pub struct Placing {
    /// The search of an attempt that lacked terrain, with its arguments.
    resume: Option<(String, Resume)>,
}

impl Placing {
    /// One attempt to register `model` to `terrain`; `missing` says whether the attempt has
    /// lacked tiles. If it has, the caller loads them and tries again. Returns the camera of
    /// the image `frame`, the solutions and the verdict. `key` tells one registration from another.
    #[allow(clippy::too_many_arguments)]
    pub fn run(
        &mut self,
        model: &Model,
        terrain: &Arc<Terrain>,
        options: register::Options,
        frame: &str,
        key: &str,
        scale: Scale,
        missing: &(dyn Fn() -> bool + Sync),
    ) -> Res<Value> {
        let options = register::Options {
            frames: vec![frame.to_owned()],
            ..options
        };
        let resume = self.resume.take().filter(|(k, _)| k == key).map(|(_, r)| r);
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
                self.resume = r.map(|r| (key.to_owned(), r));
                return Err("terrain tiles are missing".into());
            }
        };
        let file = |name: &str| -> Res<&str> {
            let f = out.files.iter().find(|f| f.0 == name);
            Ok(&f.ok_or_else(|| format!("no {name}"))?.1)
        };
        let stem = frame.trim_end_matches(".png");
        let cam: Value = serde_json::from_str(file(&format!("camera-{stem}.json"))?)
            .map_err(|e| e.to_string())?;
        let num = |a: &str, b: &str| {
            cam[a][b]
                .as_f64()
                .ok_or_else(|| format!("camera: no {a}.{b}"))
        };
        let (width, height) = (model.camera.width, model.camera.height);
        let camera = CameraJson {
            lon: num("position", "lon")?,
            lat: num("position", "lat")?,
            alt: Some(num("position", "alt")?),
            yaw: Some(num("orientation", "yaw")?),
            pitch: Some(num("orientation", "pitch")?),
            roll: Some(num("orientation", "roll")?),
            hfov_deg: Some(
                2.0 * (width as f64 / 2.0 / num("intrinsics", "fx")?)
                    .atan()
                    .to_degrees(),
            ),
            width,
            height,
            lens: None,
            refraction_k: None,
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
                    "baseline_m": s["baseline_m"],
                    "offset_from_prior_m": s["offset_from_prior_m"],
                })
            })
            .collect();
        let verdict = verdict::of_motion(&solutions, scale.key, scale.range, scale.cost_max);
        Ok(json!({ "camera": camera, "solutions": solutions, "verdict": verdict }))
    }
}
