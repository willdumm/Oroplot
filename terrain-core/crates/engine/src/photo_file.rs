//! An oriented photo on disk: a folder while an app works on it, a zip when shared.

use crate::folder::{self, at};
use crate::ops::Res;
use crate::oriented_photo::OrientedPhoto;
use std::fs;
use std::path::Path;

pub const JSON: &str = "oriented-photo.json";

pub fn load(folder: &Path) -> Res<OrientedPhoto> {
    let path = folder.join(JSON);
    OrientedPhoto::parse(&fs::read_to_string(&path).map_err(at(&path))?)
}

/// Writes the JSON in one step, so that a crash leaves the old one or the new one.
pub fn save(folder: &Path, photo: &OrientedPhoto) -> Res<()> {
    folder::write_whole(&folder.join(JSON), &photo.to_json())
}

pub fn pack(folder: &Path, out: &Path) -> Res<()> {
    load(folder)?;
    folder::pack(folder, JSON, out)
}

pub fn unpack(zip: &Path, folder: &Path) -> Res<OrientedPhoto> {
    folder::unpack(zip, folder, JSON, load)
}
