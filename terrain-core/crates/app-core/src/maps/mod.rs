//! The user's named maps: tracks, routes, places and areas (`app/docs/plan.md`, section 5b; the file: `app/docs/map-format.md`).
//!
//! [`Maps`] keeps them. [`read`] takes a file from elsewhere, [`Format`] is how a map or one thing in it leaves.

mod exchange;
mod geojson;
mod gpx;
mod kml;
mod record;
mod store;
mod time;
mod xml;

pub(crate) use exchange::file_name;
pub use exchange::{read, Format};
pub use record::{Fix, Phase, Recorded, Recording};
pub use store::{Brief, Maps, Shelf};

use geo_util::{meridional_radius, prime_vertical_radius};
use serde::{Deserialize, Serialize};
use std::hash::{BuildHasher, Hasher, RandomState};

/// Longitude and latitude.
pub type P = [f64; 2];

/// A change of height counts as climbing from this on, in metres; less may be noise of the receiver.
const CLIMB: f64 = 5.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub at: P,
    pub height: Option<f64>,
    /// Milliseconds since 1970.
    pub time: Option<i64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// A recorded line, with times.
    Track,
    /// A line without.
    Route,
    #[default]
    Place,
    Area,
}

impl Kind {
    pub fn is_line(self) -> bool {
        matches!(self, Self::Track | Self::Route)
    }
}

/// One thing in a map.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Item {
    pub id: String,
    pub name: String,
    pub note: String,
    /// `#rrggbb`
    pub color: Option<String>,
    pub kind: Kind,
    /// A place is one point. A line has a part for each stretch without a gap. An area's first part is its outline, the
    /// others are holes, each ending where it starts.
    pub parts: Vec<Vec<Point>>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Map {
    pub name: String,
    pub items: Vec<Item>,
}

/// What lists and panels say about a thing.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct About {
    pub id: String,
    pub name: String,
    pub kind: Kind,
    /// Of a line, or around an area.
    pub length_m: f64,
    pub climb_m: Option<f64>,
    /// The height of a place.
    pub height_m: Option<f64>,
    /// Without the gaps.
    pub time_s: Option<i64>,
    /// South-west and north-east.
    pub corners: [P; 2],
}

impl About {
    pub fn middle(&self) -> P {
        [0, 1].map(|k| (self.corners[0][k] + self.corners[1][k]) / 2.0)
    }
}

/// Everything a feature of a file has, before it becomes things of ours.
#[derive(Default)]
struct Shapes {
    points: Vec<Point>,
    lines: Vec<Vec<Point>>,
    areas: Vec<Vec<Vec<Point>>>,
}

impl Shapes {
    /// Each with what `like` says; the lines stay one thing.
    fn items(self, like: &Item) -> Vec<Item> {
        let make = |kind, parts| Item { kind, parts, ..like.clone() };
        let timed = self.lines.iter().flatten().any(|p| p.time.is_some());
        let mut all: Vec<_> = self.points.into_iter().map(|p| make(Kind::Place, vec![vec![p]])).collect();
        if !self.lines.is_empty() {
            all.push(make(if timed { Kind::Track } else { Kind::Route }, self.lines));
        }
        all.extend(self.areas.into_iter().map(|parts| make(Kind::Area, parts)));
        all
    }
}

impl Item {
    /// From the corners that the user set; `None` if they are too few.
    pub fn drawn(kind: Kind, corners: &[P]) -> Option<Self> {
        let points = corners.iter().map(|&at| Point { at, height: None, time: None }).collect();
        let mut item = Self { id: new_id(), kind, parts: vec![points], ..Self::default() };
        if kind == Kind::Area && corners.len() < 3 {
            return None;
        }
        item.tidy().then_some(item)
    }

    pub fn place(name: &str, at: P, height: Option<f64>) -> Self {
        Self { id: new_id(), name: name.into(), kind: Kind::Place, parts: vec![vec![Point { at, height, time: None }]], ..Self::default() }
    }

    /// Leaves out what can't be drawn. False if nothing is left.
    fn tidy(&mut self) -> bool {
        for part in &mut self.parts {
            part.retain(|p| p.at.iter().all(|v| v.is_finite()) && p.at[0].abs() <= 360.0 && p.at[1].abs() <= 90.0);
            if let (Kind::Area, Some(&first)) = (self.kind, part.first()) {
                if part.last().map(|p| p.at) != Some(first.at) {
                    part.push(first);
                }
            }
            part.iter_mut().for_each(|p| p.height = p.height.filter(|h| h.is_finite()));
        }
        let least = match self.kind {
            Kind::Place => 1,
            Kind::Track | Kind::Route => 2,
            Kind::Area => 4,
        };
        // Holes without an outline are nothing.
        if self.kind == Kind::Area && self.parts.first().is_none_or(|p| p.len() < least) {
            return false;
        }
        self.parts.retain(|p| p.len() >= least);
        !self.parts.is_empty()
    }

    pub(crate) fn about(&self) -> About {
        let points = || self.parts.iter().flatten();
        let corner = |pick: fn(f64, f64) -> f64, from: f64| points().fold([from; 2], |c, p| [pick(c[0], p.at[0]), pick(c[1], p.at[1])]);
        let line = self.kind.is_line();
        let measured = self.parts.iter().take(if line { usize::MAX } else { 1 });
        let took = |part: &Vec<Point>| Some(part.last()?.time? - part.first()?.time?);
        About {
            id: self.id.clone(),
            name: self.name.clone(),
            kind: self.kind,
            length_m: measured.map(|part| part.windows(2).map(|w| distance(w[0].at, w[1].at)).sum::<f64>()).sum(),
            climb_m: line.then(|| self.parts.iter().filter_map(|part| climb(part)).reduce(|a, b| a + b)).flatten(),
            height_m: points().next().filter(|_| self.kind == Kind::Place).and_then(|p| p.height),
            time_s: self.parts.iter().filter(|_| line).filter_map(took).reduce(|a, b| a + b).map(|ms| ms / 1000),
            corners: [corner(f64::min, f64::INFINITY), corner(f64::max, f64::NEG_INFINITY)],
        }
    }
}

/// Exact for the short steps of a track, and within a percent for some hundred kilometres.
pub(crate) fn distance(a: P, b: P) -> f64 {
    let (lat, rad) = (((a[1] + b[1]) / 2.0).to_radians(), f64::to_radians);
    (rad(b[0] - a[0]) * prime_vertical_radius(lat) * lat.cos()).hypot(rad(b[1] - a[1]) * meridional_radius(lat))
}

fn climb(part: &[Point]) -> Option<f64> {
    let mut heights = part.iter().filter_map(|p| p.height);
    let (mut at, mut up) = (heights.next()?, 0.0);
    for h in heights {
        if (h - at).abs() >= CLIMB {
            up += (h - at).max(0.0);
            at = h;
        }
    }
    Some(up)
}

pub(crate) fn new_id() -> String {
    // The standard library's keys for hash maps are random.
    engine::oriented_photo::id_text(RandomState::new().build_hasher().finish())
}

/// `#rrggbb`, in small letters, from what files have.
fn color(text: &str) -> Option<String> {
    let hex = text.trim().strip_prefix('#')?;
    let all = |n| hex.len() == n && hex.bytes().all(|b| b.is_ascii_hexdigit());
    let long = if all(3) { hex.chars().flat_map(|c| [c, c]).collect() } else { hex.to_string() };
    (all(3) || all(6)).then(|| format!("#{}", long.to_lowercase()))
}

#[cfg(test)]
mod tests;
