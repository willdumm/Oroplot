//! Saved areas: parts of the map and terrain on the phone (`app/docs/plan.md`, section 5).
//!
//! 1. [`Planner::survey`] finds the tiles of a shape in the big online archives, and so the size of every choice.
//! 2. [`Survey::job`] fixes what to fetch for one choice.
//! 3. [`Download`] writes it, in any order and over several runs of the app.
//!
//! The first and the last ask the host for byte ranges and never touch the network themselves.

mod cover;
mod download;
mod plan;

pub use cover::{cover, Shape};
pub use download::{Download, Progress};
pub use plan::{Answer, Choice, Planner, Survey};

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A part of an online file that the host should fetch. If the file no longer has the version `etag`, its parts
/// don't fit together: plan the area again.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ByteRange {
    pub url: String,
    pub etag: Option<String>,
    pub offset: u64,
    pub length: u64,
}

/// The layers that may be downloaded (`app/map/layers.json`).
#[derive(Debug, Clone, Deserialize)]
pub struct Catalog {
    pub layers: Vec<Layer>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Layer {
    pub id: String,
    /// Its file in the area's folder.
    pub file: String,
    pub attribution: String,
    /// Greatest zoom for each level of detail; a layer without this has one size for all.
    #[serde(default)]
    pub levels: BTreeMap<String, u8>,
    pub zooms: Vec<Zooms>,
    pub sources: Vec<Source>,
}

/// How far beyond the shape a layer's tiles are needed.
#[derive(Debug, Clone, Deserialize)]
pub struct Zooms {
    pub from: u8,
    pub to: u8,
    #[serde(default)]
    pub beyond_km: f64,
}

/// An online archive, or a family of them with `{x}` and `{y}` of the zoom `per` in the address.
#[derive(Debug, Clone, Deserialize)]
pub struct Source {
    pub url: String,
    pub from: u8,
    pub to: u8,
    pub per: Option<u8>,
}

/// `area.json` in the folder of a saved area.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Area {
    pub version: u32,
    pub id: String,
    pub name: String,
    pub shape: Shape,
    pub level: String,
    /// Day it was downloaded, `2027-01-01`.
    pub saved: String,
    pub layers: Vec<SavedLayer>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SavedLayer {
    pub id: String,
    pub file: String,
    pub bytes: u64,
    pub attribution: String,
}

impl Area {
    pub const FILE: &'static str = "area.json";
    pub const VERSION: u32 = 1;
}
