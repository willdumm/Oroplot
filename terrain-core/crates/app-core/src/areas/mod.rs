//! Saved areas: parts of the map and terrain on the phone (`app/docs/plan.md`, section 5).
//!
//! [`Areas`] keeps the saved ones and the downloads, and answers the map, from the phone or else from the network.
//!
//! 1. [`Planner::survey`] finds the tiles of a shape in the big online archives, and so the size of every choice.
//! 2. [`Survey::job`] fixes what to fetch for one choice.
//! 3. [`Download`] writes it, in any order and over several runs of the app.
//!
//! Nothing here touches the network: the host is asked for byte ranges, through [`Fetch`] for the small ones, and
//! with [`Areas::due`] for a download, which the system may go on with while the app is closed.

mod cover;
mod download;
mod exchange;
mod fetch;
mod plan;
mod store;

pub use cover::{cover, Shape};
pub(crate) use cover::TOO_LARGE;
pub use download::{Download, Mode, Progress, Stop};
pub use exchange::Trouble;
pub use fetch::{side_by_side, Fetch, Fetched};
pub use plan::{Choice, Planner, Survey};
pub use store::{Areas, Due, Ground, Loading, Network, Phone};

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

    pub fn bytes(&self) -> u64 {
        self.layers.iter().map(|l| l.bytes).sum()
    }
}
