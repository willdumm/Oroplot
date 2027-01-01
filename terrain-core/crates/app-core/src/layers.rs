//! The user's own layers: tiles of any server, by address. The map asks that server itself, so they show only with signal,
//! and they are never downloaded.

use crate::areas::Planner;
use crate::maps::new_id;
use crate::Res;
use engine::folder::write_whole;
use pmtiles_sync::TileType;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::RwLock;

/// Where the tiles are, as the map needs it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Tiles {
    /// Pictures, one address each, with `{z}`, `{x}` and `{y}`, `{quadkey}` or `{bbox-epsg-3857}` in it. Several servers may
    /// have the same. `tms` counts rows from the south.
    Pictures { addresses: Vec<String>, tms: bool },
    /// A PMTiles file with pictures.
    Raster { url: String },
    /// A PMTiles file with shapes, in layers of these names.
    Vector { url: String, names: Vec<String> },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OwnLayer {
    pub id: String,
    pub name: String,
    /// As the user typed it.
    pub address: String,
    pub tiles: Tiles,
}

/// Why an address can't be used: a key of `layer_hint`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Wrong {
    /// Neither an address of tiles nor of a PMTiles file.
    Address,
    /// Phones only ask servers with https.
    Insecure,
    /// Single vector tiles, which don't say what is in them.
    Shapes,
    /// No PMTiles file came.
    Answer,
    /// It couldn't be written.
    Unsaved,
}

/// What an address says by itself.
#[derive(Debug, PartialEq, Eq)]
pub enum Address {
    Done(Tiles),
    /// A PMTiles file, which has to be asked what is in it.
    Ask(String),
}

/// The words that other programs use for the same.
const WORDS: [(&str, &str); 7] = [("%7B", "{"), ("%7b", "{"), ("%7D", "}"), ("%7d", "}"), ("{zoom}", "{z}"), ("{q}", "{quadkey}"), ("{r}", "")];

/// Reads what the user typed or copied from elsewhere.
pub fn read(typed: &str) -> Result<Address, Wrong> {
    let mut url = typed.trim().to_string();
    for (from, to) in WORDS {
        url = url.replace(from, to);
    }
    if !url.contains("://") {
        url.insert_str(0, "https://");
    }
    let (scheme, rest) = url.split_once("://").unwrap();
    match scheme.to_lowercase().as_str() {
        "https" => {}
        "http" => return Err(Wrong::Insecure),
        _ => return Err(Wrong::Address),
    }
    let (host, _) = rest.split_once('/').ok_or(Wrong::Address)?;
    if !host.contains('.') || rest.contains(char::is_whitespace) {
        return Err(Wrong::Address);
    }
    let path = rest.split(['?', '#']).next().unwrap().to_lowercase();
    if path.ends_with(".pmtiles") && !url.contains('{') {
        return Ok(Address::Ask(url));
    }
    let tms = url.contains("{-y}");
    let url = url.replace("{-y}", "{y}");
    let has = |all: &[&str]| all.iter().all(|w| url.contains(w));
    if !(has(&["{z}", "{x}", "{y}"]) || has(&["{quadkey}"]) || has(&["{bbox-epsg-3857}"])) {
        return Err(Wrong::Address);
    }
    if [".pbf", ".mvt"].iter().any(|end| path.ends_with(end)) {
        return Err(Wrong::Shapes);
    }
    let addresses = servers(&url);
    let known = |a: &String| ["{z}", "{x}", "{y}", "{quadkey}", "{bbox-epsg-3857}"].iter().fold(a.clone(), |a, w| a.replace(w, ""));
    if addresses.iter().any(|a| known(a).contains(['{', '}'])) {
        return Err(Wrong::Address);
    }
    Ok(Address::Done(Tiles::Pictures { addresses, tms }))
}

/// One address for each server that `{s}` or `{switch:a,b}` stands for.
fn servers(url: &str) -> Vec<String> {
    let url = url.replace("{s}", "{switch:a,b,c}");
    let Some((before, (names, after))) = url.split_once("{switch:").and_then(|(a, b)| Some((a, b.split_once('}')?))) else { return vec![url] };
    names.split(',').map(|n| format!("{before}{n}{after}")).collect()
}

/// Asks the PMTiles file at `url` what is in it. Blocks.
pub fn ask(planner: &Planner, url: &str) -> Result<Tiles, Wrong> {
    let (kind, metadata) = planner.look_into(url).map_err(|_| Wrong::Answer)?;
    Ok(match kind {
        TileType::Mvt => {
            let about: serde_json::Value = serde_json::from_str(&metadata).unwrap_or_default();
            let names = about["vector_layers"].as_array().into_iter().flatten();
            Tiles::Vector { url: url.into(), names: names.filter_map(|l| l["id"].as_str().map(String::from)).collect() }
        }
        TileType::Unknown => return Err(Wrong::Address),
        _ => Tiles::Raster { url: url.into() },
    })
}

/// A name for a layer that the user gave none: its server.
pub fn called(typed: &str) -> String {
    let rest = typed.trim().split_once("://").map_or(typed.trim(), |(_, rest)| rest);
    let host = rest.split('/').next().unwrap_or_default();
    host.strip_prefix("{s}.").unwrap_or(host).into()
}

/// All of them, in one file. What fails leaves everything as it was.
pub struct OwnLayers {
    file: PathBuf,
    all: RwLock<Vec<OwnLayer>>,
}

impl OwnLayers {
    /// Keeps them in `folder`, beside the maps.
    pub fn open(folder: &Path) -> Self {
        let file = folder.join(".layers");
        let all = fs::read(&file).ok().and_then(|t| serde_json::from_slice(&t).ok()).unwrap_or_default();
        Self { file, all: RwLock::new(all) }
    }

    /// In the order they were added.
    pub fn list(&self) -> Vec<OwnLayer> {
        self.all.read().unwrap().clone()
    }

    fn change(&self, f: impl FnOnce(&mut Vec<OwnLayer>)) -> Res<()> {
        let mut all = self.all.write().unwrap();
        let mut new = all.clone();
        f(&mut new);
        write_whole(&self.file, &serde_json::to_string(&new).map_err(|e| e.to_string())?)?;
        *all = new;
        Ok(())
    }

    /// Adds a layer, or replaces the one with its ID.
    pub fn put(&self, layer: OwnLayer) -> Res<()> {
        let layer = OwnLayer { id: if layer.id.is_empty() { new_id() } else { layer.id }, ..layer };
        self.change(|all| match all.iter_mut().find(|l| l.id == layer.id) {
            Some(old) => *old = layer,
            None => all.push(layer),
        })
    }

    pub fn delete(&self, id: &str) -> Res<()> {
        self.change(|all| all.retain(|l| l.id != id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pictures(typed: &str) -> (Vec<String>, bool) {
        match read(typed) {
            Ok(Address::Done(Tiles::Pictures { addresses, tms })) => (addresses, tms),
            other => panic!("{typed}: {other:?}"),
        }
    }

    #[test]
    fn reads_the_addresses_that_other_programs_use() {
        let usgs = "https://basemap.nationalmap.gov/arcgis/rest/services/USGSTopo/MapServer/tile/{z}/{y}/{x}";
        assert_eq!(pictures(&format!("  {usgs}\n")), (vec![usgs.into()], false));
        assert_eq!(pictures("t.example.org/%7Bzoom%7D/%7Bx%7D/%7B-y%7D.png"), (vec!["https://t.example.org/{z}/{x}/{y}.png".into()], true));
        assert_eq!(pictures("https://{s}.example.org/{z}/{x}/{y}{r}.png").0, ["a", "b", "c"].map(|s| format!("https://{s}.example.org/{{z}}/{{x}}/{{y}}.png")));
        assert_eq!(pictures("https://{switch:t1,t2}.example.org/{q}.jpg").0, ["t1", "t2"].map(|s| format!("https://{s}.example.org/{{quadkey}}.jpg")));
        assert_eq!(pictures("https://example.org/wms?bbox={bbox-epsg-3857}&width=256").0.len(), 1);
        assert_eq!(read("https://example.org/Ski.PMTiles?key=1"), Ok(Address::Ask("https://example.org/Ski.PMTiles?key=1".into())));
    }

    #[test]
    fn says_what_is_wrong_with_an_address() {
        for typed in ["", "ski", "https://example.org", "https://example.org/map", "https://example.org/{z}/{x}.png", "ftp://example.org/{z}/{x}/{y}"] {
            assert_eq!(read(typed), Err(Wrong::Address), "{typed}");
        }
        assert_eq!(read("https://example.org/{z}/{x}/{y}.png?key={key}"), Err(Wrong::Address));
        assert_eq!(read("https://example.org/{z}/{x}/{y}.png?text=a b"), Err(Wrong::Address));
        assert_eq!(read("http://example.org/{z}/{x}/{y}.png"), Err(Wrong::Insecure));
        assert_eq!(read("https://example.org/{z}/{x}/{y}.pbf?key=1"), Err(Wrong::Shapes));
    }

    #[test]
    fn names_a_layer_after_its_server() {
        assert_eq!(called("https://{s}.example.org/{z}/{x}/{y}.png"), "example.org");
        assert_eq!(called(" tiles.example.org/ski.pmtiles"), "tiles.example.org");
    }
}
