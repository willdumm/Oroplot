//! Structure from motion on two photos of one scene: the camera of the first one comes out,
//! registered to the terrain.

use crate::ops::{height_is_searched, Res, EYE_HEIGHT_M};
use crate::placing::Placing;
use serde_json::{json, Value};
use sfm_core::pair::{self, Photo, Place, FRAMES};
use sfm_core::register::{self, Model};
use std::sync::Arc;
use terrain::Terrain;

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

    /// One attempt to register the solved pair to `terrain` (see [`Placing::run`]). `args` are a
    /// [`Place`] and `altitude`: "ground", "search" or "auto" (by `alt`), as in `solve`.
    pub fn register(
        &mut self,
        terrain: &Arc<Terrain>,
        args: &Value,
        missing: &(dyn Fn() -> bool + Sync),
    ) -> Res<Value> {
        let model = self.model.as_ref().ok_or("the pair is not solved")?;
        let mut place: Place =
            serde_json::from_value(args.clone()).map_err(|e| format!("bad arguments: {e}"))?;
        let (lon, lat) = (place.lon, place.lat);
        let ground = terrain
            .elevation(lon, lat)
            .ok_or_else(|| format!("no terrain data at {lon}, {lat}"))?;
        let mode = args.get("altitude").and_then(Value::as_str);
        let flying = height_is_searched(mode, place.alt, ground)?;
        place.standing = (!flying).then_some(EYE_HEIGHT_M);
        self.placing.run(
            model,
            terrain,
            place.options(),
            FRAMES[0],
            &args.to_string(),
            missing,
        )
    }
}
