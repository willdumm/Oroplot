//! Names on the map, read from its tiles.

use crate::areas::{cover, Areas, Shape};
use crate::maps::{distance, P};
use terrain::tile::{mercator_to_lat, mercator_to_lon, TileId};
use tiles::mvt;

/// The layer of the saved areas that has the names, its closest zoom, and the layers in its tiles.
const MAP: (&str, u8, [&str; 3]) = ("map", 14, ["pois", "places", "earth"]);
/// Farther away, in metres, is not "at" a place, and a town is larger.
const NEAR: f64 = 400.0;
const TOWN: f64 = 800.0;
/// Kinds of the layer `pois` that say where one is. Others are too large (parks, forests) or nobody goes there for a walk.
const SPOTS: [&str; 22] = [
    "aerodrome", "alpine_hut", "attraction", "beach", "camp_site", "ferry_terminal", "glacier", "grassland", "hot_spring", "hotel", "information",
    "marina", "parking", "peak", "picnic_site", "ranger_station", "shelter", "station", "viewpoint", "water", "waterfall", "winter_sports",
];

/// The place where `at` is, from the saved areas or the network. Slow.
pub fn here(areas: &Areas, at: P) -> Option<String> {
    let (layer, z, parts) = MAP;
    let corner = Shape { corners: vec![at; 3], rect: false };
    let n = f64::from(1u32 << z);
    let mut best: Option<(f64, String)> = None;
    for (x, y) in cover(&corner, z, TOWN / 1000.0).ok()? {
        let Ok(Some(tile)) = areas.tile(layer, TileId::new(z, x, y)) else { continue };
        for f in mvt::read(&tile, &parts, "name") {
            let reach = match (f.layer.as_str(), f.text("kind").unwrap_or_default()) {
                ("pois", kind) if SPOTS.contains(&kind) => NEAR,
                ("places", "locality" | "neighbourhood") => TOWN,
                ("earth", _) => NEAR,
                _ => continue,
            };
            let p = [mercator_to_lon((f64::from(x) + f.at[0]) / n), mercator_to_lat((f64::from(y) + f.at[1]) / n)];
            let away = distance(at, p) / reach;
            if away <= 1.0 && best.as_ref().is_none_or(|b| away < b.0) {
                best = f.text("name").map(|name| (away, name.into()));
            }
        }
    }
    best.map(|b| b.1)
}
