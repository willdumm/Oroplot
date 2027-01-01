//! Files from other programs and for them.

use super::{geojson, gpx, kml, new_id, xml, Map};
use crate::Res;
use engine::folder::{at, read_packed, MAX_JSON_BYTES};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;

/// How a map, or one thing in it, is given to others.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Format {
    /// For Oroplot itself: the GeoJSON with an ending of our own, so that the phone opens it here.
    Map,
    Gpx,
    Kml,
    Geojson,
}

impl Format {
    pub fn write(self, map: &Map) -> String {
        match self {
            Self::Map | Self::Geojson => geojson::write(map),
            Self::Gpx => gpx::write(map),
            Self::Kml => kml::write(map),
        }
    }

    /// The map's name as a file name.
    pub fn file_name(self, name: &str) -> String {
        let end = match self {
            Self::Map => "oroplotmap",
            Self::Gpx => "gpx",
            Self::Kml => "kml",
            Self::Geojson => "geojson",
        };
        file_name(name, end)
    }
}

/// A name that the user gave, as a file name that every system takes.
pub(crate) fn file_name(name: &str, end: &str) -> String {
    let safe: String = name.chars().map(|c| if c.is_control() || r#"/\:*?"<>|"#.contains(c) { '-' } else { c }).take(80).collect();
    let safe = safe.trim_matches(['.', ' ']);
    format!("{}.{end}", if safe.is_empty() { "map" } else { safe })
}

/// Reads GPX, KML, KMZ, GeoJSON or a map of ours, by what is in the file. `name` is the file's, for what has none.
pub fn read(file: &Path, name: &str) -> Res<Map> {
    if fs::metadata(file).map_err(at(file))?.len() > MAX_JSON_BYTES {
        return Err("this file is too large".into());
    }
    let mut bytes = fs::read(file).map_err(at(file))?;
    if bytes.starts_with(b"PK") {
        bytes = read_packed(file, "kml")?;
    }
    let text = decode(&bytes);
    let mut map = if text.trim_start().starts_with('<') {
        xml::parse(&text, |root| match root.tag_name().name() {
            "gpx" => gpx::read(root),
            "kml" => kml::read(root),
            other => Err(format!("{other} is neither GPX nor KML")),
        })?
    } else {
        geojson::read(&text)?
    };
    if map.name.is_empty() {
        map.name = name.rsplit_once('.').map_or(name, |(stem, _)| stem).into();
    }
    map.items.retain_mut(|i| i.tidy());
    let mut nameless = 0;
    for i in &mut map.items {
        i.id = new_id(); // it may come a second time
        if i.name.is_empty() {
            nameless += 1;
            i.name = if nameless == 1 { map.name.clone() } else { format!("{} {nameless}", map.name) };
        }
    }
    Ok(map)
}

fn decode(bytes: &[u8]) -> String {
    let wide = |two: fn([u8; 2]) -> u16| String::from_utf16_lossy(&bytes[2..].chunks_exact(2).map(|b| two([b[0], b[1]])).collect::<Vec<_>>());
    match bytes {
        [0xff, 0xfe, ..] => wide(u16::from_le_bytes),
        [0xfe, 0xff, ..] => wide(u16::from_be_bytes),
        [0xef, 0xbb, 0xbf, rest @ ..] => String::from_utf8_lossy(rest).into(),
        // What isn't UTF-8 is nearly always Latin-1.
        _ => std::str::from_utf8(bytes).map_or_else(|_| bytes.iter().map(|&b| b as char).collect(), Into::into),
    }
}
