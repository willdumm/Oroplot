//! The oriented photo file (`app/docs/oriented-photo-format.md`): a photo's camera in many
//! versions by many people, with the evidence for each. Only what the engine uses has types. All
//! other fields are kept as they are, so a newer app's additions survive an older one.

use crate::lens::LensJson;
use crate::ops::{CameraJson, Res};
use geo_util::LonLatAlt;
use monoplot::camera::{Camera, Orientation};
use nalgebra::{Quaternion, Rotation3, UnitQuaternion};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};
use std::collections::{BTreeMap, BTreeSet};

pub const FORMAT: &str = "oriented-photo";
pub const FORMAT_VERSION: u32 = 1;
/// Evidence of a published copy: what people drew. The phone's own (`position`, `heading`,
/// `gravity`), and any type this version doesn't know, stay out.
const PUBLIC_EVIDENCE: [&str; 5] = ["point", "ridge", "skyline", "mask", "hint"];
/// A quaternion whose length is further from 1 is taken as a mistake, not as rounding.
const UNIT_TOLERANCE: f64 = 1e-3;

/// Fields this version doesn't know.
type Other = Map<String, Value>;
type Table = BTreeMap<String, Value>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OrientedPhoto {
    pub format: String,
    pub format_version: u32,
    pub id: String,
    pub title: Option<String>,
    pub captured: Option<String>,
    pub image: Image,
    /// The version that the owner of this copy uses.
    pub current: Option<String>,
    #[serde(default)]
    pub versions: Vec<Version>,
    #[serde(default)]
    pub evidence: Table,
    #[serde(default)]
    pub people: Table,
    #[serde(default)]
    pub solvers: Table,
    pub capture: Option<Value>,
    #[serde(flatten)]
    pub other: Other,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Image {
    /// `null` where the photo is left out.
    pub file: Option<String>,
    pub sha256: Option<String>,
    pub width: u32,
    pub height: u32,
    #[serde(flatten)]
    pub other: Other,
}

/// One answer to where the camera was. It never changes; an edit makes another one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Version {
    pub id: String,
    #[serde(default)]
    pub parents: Vec<String>,
    /// Key in `people`.
    pub by: Option<String>,
    pub at: Option<String>,
    pub camera: VersionCamera,
    /// Key in `solvers`.
    pub solver: Option<String>,
    /// Keys in `evidence`. One that is missing there was left out of this copy.
    #[serde(default)]
    pub evidence: Vec<String>,
    #[serde(default)]
    pub ignored: Vec<String>,
    /// `note`, `method`, `quality` and what is unknown.
    #[serde(flatten)]
    pub other: Other,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VersionCamera {
    pub pose: GeoPose,
    pub undulation_m: f64,
    pub lens: Lens,
    pub refraction_k: Option<f64>,
    #[serde(flatten)]
    pub other: Other,
}

/// OGC GeoPose 1.0, Basic-Quaternion: turns camera axes (x right, y down, z forward) into east,
/// north, up at the position.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoPose {
    pub position: GeoPosition,
    pub quaternion: Xyzw,
}

/// Degrees, and metres above the ellipsoid.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoPosition {
    pub lat: f64,
    pub lon: f64,
    pub h: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Xyzw {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

/// A COLMAP camera model for the photo at full size.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Lens {
    pub model: String,
    pub params: Vec<f64>,
    /// How the lens is known. A guessed one limits what a small misfit proves.
    pub source: Option<String>,
    #[serde(flatten)]
    pub other: Other,
}

impl VersionCamera {
    /// The engine's camera `c`, for a photo of `width` x `height` px. `c` may be for a smaller copy.
    pub fn from_json(c: &CameraJson, width: u32, height: u32, undulation_m: f64, lens_source: Option<String>) -> Res<Self> {
        let known = |v: Option<f64>, name: &str| v.ok_or_else(|| format!("the camera has no {name}"));
        let turn = Orientation::new(known(c.yaw, "yaw")?, known(c.pitch, "pitch")?, known(c.roll, "roll")?);
        let q = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(turn.enu_from_cam()));
        // q and -q are the same turn.
        let q = if q.w < 0.0 { -q.into_inner() } else { q.into_inner() };
        let small = LensJson::from_intrinsics(&c.intrinsics()?, c.width, c.height);
        let lens = LensJson::from_intrinsics(&small.intrinsics(width, height)?, width, height);
        Ok(Self {
            pose: GeoPose {
                position: GeoPosition { lat: c.lat, lon: c.lon, h: known(c.alt, "alt")? + undulation_m },
                quaternion: Xyzw { x: q.i, y: q.j, z: q.k, w: q.w },
            },
            undulation_m,
            lens: Lens { model: lens.model, params: lens.params, source: lens_source, other: Map::new() },
            refraction_k: Some(c.refraction_k()),
            other: Map::new(),
        })
    }

    /// The camera for the engine's operations, at the photo's full size.
    pub fn to_json(&self, width: u32, height: u32) -> Res<CameraJson> {
        let (p, q) = (self.pose.position, self.pose.quaternion);
        let q = Quaternion::new(q.w, q.x, q.y, q.z);
        if !((q.norm() - 1.0).abs() < UNIT_TOLERANCE) {
            return Err(format!("the quaternion's length is {}, not 1", q.norm()));
        }
        let turn = Orientation::from_enu_from_cam(UnitQuaternion::from_quaternion(q).to_rotation_matrix().matrix());
        let lens = LensJson { model: self.lens.model.clone(), params: self.lens.params.clone(), width, height };
        let camera = Camera::with_refraction(
            LonLatAlt::new(p.lon, p.lat, p.h - self.undulation_m),
            turn,
            lens.intrinsics(width, height)?,
            width,
            height,
            self.refraction_k.unwrap_or(geo_util::DEFAULT_REFRACTION_K),
        );
        Ok(CameraJson::with_lens(&camera))
    }
}

/// Where a copy's short keys for people or solvers went in the merged file.
type Keys = BTreeMap<String, String>;

/// Adds `theirs` to `mine`. Entries that `same` finds equal share a key; a taken key gets a new one.
fn merge_keyed(mine: &mut Table, theirs: Table, letter: char, same: impl Fn(&Value, &Value) -> bool) -> Keys {
    let mut keys = Keys::new();
    for (key, value) in theirs {
        let known = mine.iter().find(|(_, v)| same(v, &value)).map(|(k, _)| k.clone());
        let to = known.unwrap_or_else(|| {
            let fresh = (1..).map(|n| format!("{letter}{n}"));
            let to = std::iter::once(key.clone()).chain(fresh).find(|k| !mine.contains_key(k)).expect("endless");
            mine.insert(to.clone(), value);
            to
        });
        keys.insert(key, to);
    }
    keys
}

fn rename(key: &mut Option<String>, keys: &Keys) {
    if let Some(to) = key.as_ref().and_then(|k| keys.get(k)) {
        *key = Some(to.clone());
    }
}

/// Adds the fields of `theirs` that `mine` lacks or doesn't know.
fn fill(mine: &mut Other, theirs: Other) {
    for (k, v) in theirs {
        let slot = mine.entry(k).or_insert(Value::Null);
        if slot.is_null() {
            *slot = v;
        }
    }
}

impl OrientedPhoto {
    /// Reads `oriented-photo.json`, and refuses what this version would misunderstand.
    pub fn parse(json: &str) -> Res<Self> {
        Self::from_value(serde_json::from_str(json).map_err(|e| format!("oriented photo: {e}"))?)
    }

    pub fn from_value(v: Value) -> Res<Self> {
        // First, so that the reason is clear: a newer format may not have these fields at all.
        if v["format"] != FORMAT {
            return Err("this is not an oriented photo".into());
        }
        let version = v["format_version"].as_u64().ok_or("oriented photo: no format_version")?;
        if version > u64::from(FORMAT_VERSION) {
            return Err(format!("this oriented photo needs a newer app (format {version})"));
        }
        let photo: Self = serde_json::from_value(v).map_err(|e| format!("oriented photo: {e}"))?;
        photo.check()?;
        Ok(photo)
    }

    fn check(&self) -> Res<()> {
        let ids: BTreeSet<_> = self.versions.iter().map(|v| &v.id).collect();
        if ids.len() != self.versions.len() {
            return Err("oriented photo: two versions have the same id".into());
        }
        if self.current.as_ref().is_some_and(|c| !ids.contains(c)) {
            return Err("oriented photo: the current version is missing".into());
        }
        if self.image.width == 0 || self.image.height == 0 {
            return Err("oriented photo: the image has no size".into());
        }
        Ok(())
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("every key is text")
    }

    /// The version `id`, or the current one.
    pub fn version(&self, id: Option<&str>) -> Res<&Version> {
        let id = id.or(self.current.as_deref()).ok_or("the photo has no current version")?;
        self.versions.iter().find(|v| v.id == id).ok_or_else(|| format!("the photo has no version {id}"))
    }

    pub fn camera(&self, id: Option<&str>) -> Res<CameraJson> {
        self.version(id)?.camera.to_json(self.image.width, self.image.height)
    }

    /// Adds a version with its new evidence and makes it the current one.
    pub fn add(&mut self, version: Version, evidence: Table) -> Res<()> {
        if self.versions.iter().any(|v| v.id == version.id) {
            return Err(format!("version {} exists already, and versions don't change", version.id));
        }
        if let Some(k) = evidence.iter().find(|(k, v)| self.evidence.get(*k).is_some_and(|old| old != *v)).map(|(k, _)| k) {
            return Err(format!("evidence {k} exists already, and evidence doesn't change"));
        }
        if let Some(k) = version.evidence.iter().find(|k| !evidence.contains_key(*k) && !self.evidence.contains_key(*k)) {
            return Err(format!("the version uses evidence {k}, which isn't there"));
        }
        if let Some(k) = version.ignored.iter().find(|k| !version.evidence.contains(k)) {
            return Err(format!("the version ignores {k}, which isn't in its evidence"));
        }
        self.evidence.extend(evidence);
        self.current = Some(version.id.clone());
        self.versions.push(version);
        Ok(())
    }

    /// Adds what another copy of the same photo has, and returns the versions that are new here.
    /// The title, the current version and everything else that is a choice stay as they are.
    pub fn merge(&mut self, theirs: Self) -> Res<Vec<String>> {
        if theirs.id != self.id {
            return Err("these are two different photos".into());
        }
        if (theirs.image.width, theirs.image.height) != (self.image.width, self.image.height) {
            return Err("the two copies have images of different sizes".into());
        }
        let people = merge_keyed(&mut self.people, theirs.people, 'p', |a, b| match (a.get("id"), b.get("id")) {
            (Some(a), Some(b)) => a == b,
            _ => a == b,
        });
        let solvers = merge_keyed(&mut self.solvers, theirs.solvers, 's', |a, b| a == b);
        for (k, mut v) in theirs.evidence {
            let by = v.get("by").and_then(Value::as_str).and_then(|by| people.get(by));
            if let Some(to) = by {
                v["by"] = to.clone().into();
            }
            self.evidence.entry(k).or_insert(v);
        }
        let known: BTreeSet<_> = self.versions.iter().map(|v| v.id.clone()).collect();
        let mut added = Vec::new();
        for mut v in theirs.versions {
            if !known.contains(&v.id) {
                rename(&mut v.by, &people);
                rename(&mut v.solver, &solvers);
                added.push(v.id.clone());
                self.versions.push(v);
            }
        }
        self.title = self.title.take().or(theirs.title);
        self.captured = self.captured.take().or(theirs.captured);
        self.current = self.current.take().or(theirs.current);
        self.capture = self.capture.take().or(theirs.capture);
        // The file and its hash belong together.
        if self.image.file.is_none() && theirs.image.file.is_some() {
            self.image.file = theirs.image.file;
            self.image.sha256 = theirs.image.sha256;
        }
        fill(&mut self.image.other, theirs.image.other);
        fill(&mut self.other, theirs.other);
        Ok(added)
    }

    /// Keeps only the versions `ids` and the current one, and of evidence, people and solvers
    /// only what these use.
    pub fn thin(&mut self, ids: &[String]) {
        let current = self.current.clone();
        self.versions.retain(|v| ids.contains(&v.id) || current.as_ref() == Some(&v.id));
        let used: BTreeSet<_> = self.versions.iter().flat_map(|v| v.evidence.iter().chain(&v.ignored)).collect();
        self.evidence.retain(|k, _| used.contains(k));
        let authors = self.evidence.values().filter_map(|e| e["by"].as_str());
        let people: BTreeSet<_> = self.versions.iter().filter_map(|v| v.by.as_deref()).chain(authors).collect();
        self.people.retain(|k, _| people.contains(k.as_str()));
        let solvers: BTreeSet<_> = self.versions.iter().filter_map(|v| v.solver.as_ref()).collect();
        self.solvers.retain(|k, _| solvers.contains(k));
    }

    /// A copy for strangers: no phone data, nothing unknown, and earlier versions only with
    /// `history`. `image` is the file with its metadata removed and that file's hash; without it
    /// the copy has no photo.
    pub fn published(&self, history: bool, image: Option<(String, String)>) -> Self {
        let mut copy = self.clone();
        copy.capture = None;
        copy.other.clear();
        copy.evidence.retain(|_, e| PUBLIC_EVIDENCE.iter().any(|t| e["type"] == *t));
        let ids: Vec<_> = copy.versions.iter().filter(|_| history).map(|v| v.id.clone()).collect();
        copy.thin(&ids);
        match image {
            Some((file, sha256)) => (copy.image.file, copy.image.sha256) = (Some(file), Some(sha256)),
            None => copy.image.file = None,
        }
        copy
    }
}

/// 64 random bits as an ID: 11 characters that are safe in names and addresses.
pub fn id_text(random: u64) -> String {
    const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    (0..11).map(|i| DIGITS[(random >> (6 * i) & 63) as usize] as char).collect()
}

#[derive(Deserialize)]
struct NewVersion {
    camera: CameraJson,
    lens_source: Option<String>,
    /// Left to the geoid grid where the build has one.
    undulation_m: Option<f64>,
    /// The version without its camera; parents default to the current one.
    version: Map<String, Value>,
    #[serde(default)]
    evidence: Table,
}

fn undulation(lon: f64, lat: f64) -> Res<f64> {
    #[cfg(feature = "geoid")]
    return Ok(geo_util::GeoidModel::undulation(geo_util::egm2008(), lon, lat));
    #[cfg(not(feature = "geoid"))]
    Err(format!("undulation_m required at {lon}, {lat}: this build has no geoid grid"))
}

/// The operations on a photo file, as [`crate::calc`] has them; `None` for another name.
pub(crate) fn calc(op: &str, args: &Value) -> Option<Res<Value>> {
    let op = match op {
        "photo_read" => read,
        "photo_camera" => camera,
        "photo_add_version" => add_version,
        "photo_merge" => merge,
        "photo_thin" => thin,
        "photo_publish" => publish,
        _ => return None,
    };
    Some(op(args))
}

fn photo(v: &Value) -> Res<OrientedPhoto> {
    OrientedPhoto::from_value(v.clone())
}

fn read(args: &Value) -> Res<Value> {
    Ok(serde_json::json!(OrientedPhoto::parse(args["text"].as_str().ok_or("photo_read: text required")?)?))
}

fn camera(args: &Value) -> Res<Value> {
    Ok(serde_json::json!(photo(&args["photo"])?.camera(args["version"].as_str())?))
}

fn add_version(args: &Value) -> Res<Value> {
    let mut p = photo(&args["photo"])?;
    let mut new = NewVersion::deserialize(args).map_err(|e| format!("photo_add_version: {e}"))?;
    let c = &new.camera;
    let n = new.undulation_m.map_or_else(|| undulation(c.lon, c.lat), Ok)?;
    let camera = VersionCamera::from_json(c, p.image.width, p.image.height, n, new.lens_source)?;
    new.version.insert("camera".into(), serde_json::json!(camera));
    new.version.entry("parents").or_insert_with(|| p.current.iter().cloned().collect());
    let version = serde_json::from_value(new.version.into()).map_err(|e| format!("photo_add_version: {e}"))?;
    p.add(version, new.evidence)?;
    Ok(serde_json::json!(p))
}

fn merge(args: &Value) -> Res<Value> {
    let mut mine = photo(&args["photo"])?;
    let added = mine.merge(photo(&args["other"])?)?;
    Ok(serde_json::json!({ "photo": mine, "added": added }))
}

fn thin(args: &Value) -> Res<Value> {
    let mut p = photo(&args["photo"])?;
    p.thin(&Vec::deserialize(&args["versions"]).map_err(|e| format!("photo_thin: {e}"))?);
    Ok(serde_json::json!(p))
}

fn publish(args: &Value) -> Res<Value> {
    let image = match (args["file"].as_str(), args["sha256"].as_str()) {
        (Some(f), Some(s)) => Some((f.into(), s.into())),
        (None, None) => None,
        _ => return Err("photo_publish: file and sha256 go together".into()),
    };
    Ok(serde_json::json!(photo(&args["photo"])?.published(args["history"] == true, image)))
}
