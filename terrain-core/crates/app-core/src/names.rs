//! Places by name: what the map's tiles and the user's own things are called, and coordinates.

use crate::areas::{cover, Area, Areas, Shape};
use crate::maps::{distance, P};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::sync::{Arc, Mutex};
use terrain::tile::{mercator_to_lat, mercator_to_lon, TileId};
use tiles::mvt::{self, Feature};

/// The layer of the saved areas that has the names.
const MAP: &str = "map";
/// Farther away, in metres, is not "at" a place, and a town is larger.
const NEAR: f64 = 400.0;
const TOWN: f64 = 800.0;
/// Kinds that say where one is. Others are too large (parks, forests) or nobody goes there for a walk.
const SPOTS: [&str; 24] = [
    "aerodrome", "alpine_hut", "attraction", "beach", "camp_site", "cliff", "ferry_terminal", "glacier", "grassland", "hot_spring", "hotel",
    "information", "island", "marina", "parking", "peak", "picnic_site", "ranger_station", "shelter", "station", "viewpoint", "water",
    "waterfall", "winter_sports",
];
const TOWNS: [&str; 2] = ["locality", "neighbourhood"];
/// Roads, trails and rivers are cut up by the tiles. Of pieces within about this many tiles, one is enough.
const PIECES: u32 = 4;
/// How many results are shown.
const MOST: usize = 30;

/// Something on the map with a name.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Spot {
    pub name: String,
    /// Key of `place_kind` and `search_kind`.
    pub kind: String,
    pub at: P,
    /// The saved area, or for the user's own things the map.
    pub area: String,
    /// The user's own thing with this ID.
    pub id: Option<String>,
}

/// What the map calls the kind, in our few words.
pub fn kind(of: &str) -> &'static str {
    match of {
        "peak" => "summit",
        "waterfall" => "falls",
        "path" => "trail",
        "water" | "lake" | "river" | "stream" | "hot_spring" | "bay" | "strait" | "fjord" => "water",
        "camp_site" | "alpine_hut" | "shelter" => "camp",
        "highway" | "major_road" | "minor_road" | "other" => "road",
        _ => "place",
    }
}

/// The named things in a tile and where they are.
fn named(tile: &[u8], z: u8, x: u32, y: u32, parts: &[&str]) -> impl Iterator<Item = (Feature, P)> {
    let n = f64::from(1u32 << z);
    mvt::read(tile, parts, "name").into_iter().map(move |f| {
        let at = [mercator_to_lon((f64::from(x) + f.at[0]) / n), mercator_to_lat((f64::from(y) + f.at[1]) / n)];
        (f, at)
    })
}

/// The place where `at` is, from the saved areas or the network. Slow.
pub fn here(areas: &Areas, at: P) -> Option<String> {
    let (here, z) = (Shape { corners: vec![at; 3], rect: false }, areas.planner().max_zoom(MAP));
    let mut best: Option<(f64, String)> = None;
    for (x, y) in cover(&here, z, TOWN / 1000.0).ok()? {
        let Ok(Some(tile)) = areas.tile(MAP, TileId::new(z, x, y)) else { continue };
        for (f, p) in named(&tile, z, x, y, &["pois", "places", "earth"]) {
            let kind = f.text("kind").unwrap_or_default();
            let reach = if TOWNS.contains(&kind) { TOWN } else if SPOTS.contains(&kind) { NEAR } else { continue };
            let away = distance(at, p) / reach;
            if away <= 1.0 && best.as_ref().is_none_or(|b| away < b.0) {
                best = f.text("name").map(|name| (away, name.into()));
            }
        }
    }
    best.map(|b| b.1)
}

/// All names of the saved areas, read at the first search and again after the areas changed.
#[derive(Default)]
pub struct Names {
    read: Mutex<(Vec<Area>, Arc<Vec<(String, Spot)>>)>,
}

impl Names {
    fn all(&self, areas: &Areas) -> Arc<Vec<(String, Spot)>> {
        let (files, z) = (areas.files(MAP), areas.planner().max_zoom(MAP));
        let now: Vec<_> = files.iter().map(|f| f.0.clone()).collect();
        let mut read = self.read.lock().unwrap();
        if read.0 != now {
            let (mut all, mut seen) = (Vec::new(), HashSet::new());
            for (area, file) in files {
                for (x, y) in cover(&area.shape, z, 0.0).unwrap_or_default() {
                    let Ok(Some(tile)) = file.get_tile(z, x, y) else { continue };
                    for (f, at) in named(&tile, z, x, y, &["pois", "places", "earth", "water", "roads"]) {
                        let (name, kind) = (f.text("name").unwrap_or_default(), kind(f.text("kind").unwrap_or_default()));
                        if seen.insert((name.to_string(), kind, x / PIECES, y / PIECES)) {
                            all.push((plain(name), Spot { name: name.into(), kind: kind.into(), at, area: area.name.clone(), id: None }));
                        }
                    }
                }
            }
            *read = (now, Arc::new(all));
        }
        read.1.clone()
    }

    /// What has a word that begins like `text`, nearest to `from` first. `own` are the user's things. Slow.
    pub fn find(&self, areas: &Areas, own: Vec<Spot>, text: &str, from: P) -> Vec<Spot> {
        let text = plain(text.trim());
        let fits = |name: &str| name.match_indices(&text).any(|(i, _)| name[..i].chars().next_back().is_none_or(|c| !c.is_alphanumeric()));
        let own = own.into_iter().map(|s| (plain(&s.name), s));
        let all = self.all(areas);
        let mut found: Vec<_> = own.chain(all.iter().filter(|s| s.0.contains(&text)).cloned()).filter(|s| fits(&s.0)).map(|s| (distance(s.1.at, from), s.1)).collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        // The next piece of the same trail is no second result.
        let mut seen = HashSet::new();
        found.retain(|(_, s)| s.id.is_some() || seen.insert((s.name.clone(), s.kind.clone(), (s.at[0] * 5.0).round() as i64, (s.at[1] * 5.0).round() as i64)));
        found.into_iter().map(|f| f.1).take(MOST).collect()
    }
}

/// Small letters without accents, as people type.
fn plain(text: &str) -> String {
    let one = |c: char| match c {
        'à'..='å' => 'a',
        'ç' => 'c',
        'è'..='ë' => 'e',
        'ì'..='ï' => 'i',
        'ñ' => 'n',
        'ò'..='ö' | 'ø' => 'o',
        'ù'..='ü' => 'u',
        'ý' | 'ÿ' => 'y',
        '’' | 'ʻ' => '\'',
        c => c,
    };
    text.to_lowercase().chars().map(one).collect()
}

/// Longitude and latitude from `46.80, -121.72`, `N 46° 48.03' W 121° 43.4'` and the like: latitude first, unless letters say otherwise.
pub fn coordinates(text: &str) -> Option<P> {
    let (mut numbers, mut letters, mut number) = (Vec::<f64>::new(), String::new(), String::new());
    for c in text.to_uppercase().chars().chain([' ']) {
        if c.is_ascii_digit() || c == '.' || (c == '-' && number.is_empty()) {
            number.push(c);
            continue;
        }
        if !number.is_empty() {
            numbers.push(std::mem::take(&mut number).parse().ok()?);
        }
        match c {
            'N' | 'S' | 'E' | 'W' => letters.push(c),
            _ if c.is_alphanumeric() => return None,
            _ => {}
        }
    }
    let half = numbers.len() / 2;
    if numbers.len() % 2 == 1 || !(1..=3).contains(&half) || !matches!(letters.len(), 0 | 2) {
        return None;
    }
    let side = |part: &[f64], letter: Option<char>| {
        let size = part.iter().zip([1.0, 60.0, 3600.0]).map(|(v, by)| v.abs() / by).sum::<f64>();
        if part[0].is_sign_negative() || matches!(letter, Some('S' | 'W')) { -size } else { size }
    };
    let mut letter = letters.chars();
    let (a, b) = (side(&numbers[..half], letter.next()), side(&numbers[half..], letter.next()));
    let east_first = letters.starts_with(['E', 'W']);
    if letters.len() == 2 && letters.ends_with(['E', 'W']) == east_first {
        return None; // the same direction twice
    }
    let [lon, lat] = if east_first { [a, b] } else { [b, a] };
    (lon.abs() <= 180.0 && lat.abs() <= 85.0).then_some([lon, lat])
}

/// As the app names a point that has no name.
pub fn written([lon, lat]: P) -> String {
    format!("{lat:.5}, {lon:.5}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coordinates_as_people_write_them() {
        let near = |text: &str, want: P| {
            let got = coordinates(text).unwrap_or_else(|| panic!("{text}"));
            assert!(distance(got, want) < 20.0, "{text}: {got:?}");
        };
        let rainier = [-121.7603, 46.8529];
        for text in ["46.8529, -121.7603", "46.8529 -121.7603", "46.8529N 121.7603W", "W121.7603 N46.8529", "46°51'10.4\"N 121°45'37\"W", "N 46° 51.174' W 121° 45.618'"] {
            near(text, rainier);
        }
        near("-33.9, 18.4", [18.4, -33.9]);
        assert_eq!(coordinates(&written(rainier)), Some(rainier));
        for text in ["", "46.85", "Camp 2, 3", "Route 410", "95, 20", "46 51 121", "46N 121N", "1.2.3, 4"] {
            assert_eq!(coordinates(text), None, "{text}");
        }
    }

    #[test]
    fn names_are_found_by_the_start_of_a_word() {
        let spot = |name: &str, lon: f64| Spot { name: name.into(), at: [lon, 46.0], id: Some(name.into()), ..Spot::default() };
        let own = vec![spot("Mount Élan", 3.0), spot("Elandale", 2.0), spot("Relan", 1.0), spot("Lac-Élan", 1.5)];
        let dir = std::env::temp_dir().join(format!("names-{:?}", std::thread::current().id()));
        struct Nothing;
        impl crate::areas::Fetch for Nothing {
            fn fetch(&self, _: &crate::areas::ByteRange) -> Result<crate::areas::Fetched, String> {
                Err("no signal".into())
            }
        }
        let areas = Areas::open(&dir, r#"{"layers": []}"#, Arc::new(Nothing)).unwrap();
        let found = Names::default().find(&areas, own, " elan", [0.0, 46.0]);
        assert_eq!(found.iter().map(|s| &*s.name).collect::<Vec<_>>(), ["Lac-Élan", "Elandale", "Mount Élan"]);
    }
}
