//! Structure from motion on two photos of one scene: the camera of the first one comes out,
//! registered to the terrain.

use crate::ops::{parse, height_is_searched, Res, EYE_HEIGHT_M};
use crate::placing::{Placing, Scale};
use crate::shots::{whereabouts, LonLat, Shot};
use serde::Deserialize;
use serde_json::{json, Value};
use sfm_core::pair::{self, Photo, Place, FRAMES};
use sfm_core::register::{self, Model};
use std::sync::Arc;
use terrain::Terrain;

/// A registration's cost from which it is not to be trusted: right ones were below 66.
const COST_MAX: f64 = 70.0;
/// The search reaches this many times the first position's error (`sfm_core::pair`).
const RADIUS_SIGMAS: f64 = 4.0;

/// Arguments of [`Pair::register`].
#[derive(Deserialize)]
struct RegisterArgs {
    /// Where the first photo is taken to be from; `alt` (m) is a soft prior.
    lon: f64,
    lat: f64,
    alt: Option<f64>,
    /// "ground", "search" or "auto" (by `alt`), as in `solve`.
    altitude: Option<String>,
    /// How far (m) to search at least, from 0 on.
    #[serde(default)]
    radius: f64,
    /// Shortest and longest plausible distance between the photos (m).
    distance: (f64, f64),
    /// What the photos' metadata says.
    #[serde(default)]
    photos: [Shot; 2],
}

impl RegisterArgs {
    fn place(&self, ground: f64) -> Res<Place> {
        let start = LonLat { lon: self.lon, lat: self.lat };
        let w = whereabouts(start, &self.photos);
        let flying = height_is_searched(self.altitude.as_deref(), self.alt, ground)?;
        Ok(Place {
            lon: self.lon,
            lat: self.lat,
            alt: self.alt,
            accuracy: w.accuracy.max(self.radius / RADIUS_SIGMAS),
            second: w.second,
            direction_accuracy: w.direction_accuracy,
            distance: self.distance,
            gravity: [self.photos[0].down, self.photos[1].down],
            standing: (!flying).then_some(EYE_HEIGHT_M),
        })
    }
}

/// Two photos on their way through matching, bundle adjustment and registration.
#[derive(Default)]
pub struct Pair {
    photos: Vec<Photo>,
    /// Index pairs of the photos' matching features, from the first solve on.
    matches: Option<Vec<(usize, usize)>>,
    model: Option<Model>,
    placing: Placing,
}

impl Pair {
    /// Adds a photo (8-bit grey, row-major, upright, at most [`pair::MATCH_SIZE`] px a side).
    /// Returns its number of features.
    pub fn push_photo(&mut self, width: usize, height: usize, grey: &[u8]) -> Res<usize> {
        if self.photos.len() == 2 {
            return Err("the pair has its two photos".into());
        }
        let photo = Photo::new(width, height, grey).map_err(|e| e.to_string())?;
        let n = photo.feature_count();
        self.photos.push(photo);
        Ok(n)
    }

    /// The camera's movement between the photos and the scene's points, for each photo's focal
    /// length (px, at its size). It can be solved again for other focal lengths.
    pub fn solve(&mut self, focal_px: [f64; 2]) -> Res<Value> {
        let [a, b] = &self.photos[..] else {
            return Err("the pair needs two photos".into());
        };
        if self.matches.is_none() {
            self.matches = Some(pair::matches(a, b).map_err(|e| e.to_string())?);
        }
        let matches = self.matches.as_deref().unwrap_or_default();
        self.model = None;
        self.placing = Placing::default();
        let tracks = pair::tracks(a, b, matches, focal_px);
        let solved = pair::solve(tracks, focal_px[0], &|_| ()).map_err(|e| e.to_string())?;
        self.model = Some(register::parse_model(&solved.model).map_err(|e| e.to_string())?);
        let r = &solved.report;
        Ok(json!({ "matches": matches.len(), "used": r.tracks_used, "rms_px": r.rms_px }))
    }

    /// Forgets a registration that lacked terrain: its grids come from the terrain it had.
    pub fn terrain_changed(&mut self) {
        self.placing = Placing::default();
    }

    /// One attempt to register the solved pair to `terrain` (see [`Placing::run`]).
    pub fn register(
        &mut self,
        terrain: &Arc<Terrain>,
        args: &Value,
        missing: &(dyn Fn() -> bool + Sync),
    ) -> Res<Value> {
        let model = self.model.as_ref().ok_or("the pair is not solved")?;
        let a: RegisterArgs = parse(args)?;
        let (lon, lat) = (a.lon, a.lat);
        let ground = terrain
            .elevation(lon, lat)
            .ok_or_else(|| format!("no terrain data at {lon}, {lat}"))?;
        let scale = Scale {
            key: "baseline_m",
            range: a.distance,
            cost_max: COST_MAX,
        };
        self.placing.run(
            model,
            terrain,
            a.place(ground)?.options(),
            FRAMES[0],
            &args.to_string(),
            scale,
            missing,
        )
    }
}
