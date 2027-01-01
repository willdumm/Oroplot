//! A saved area as one file, for another phone: its folder, zipped.

use super::{Area, Areas};
use crate::maps::{file_name, new_id};
use crate::Res;
use engine::folder::{at, pack, unpack};
use pmtiles_sync::Reader;
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::path::{Component, Path, PathBuf};

/// For an area on its way to another phone.
const OUT: &str = ".out";
/// For one that comes, with a name of its own after it.
const IN: &str = ".in-";

/// Why an area can't be given or taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Trouble {
    /// The phone has no room for it.
    Full,
    /// It comes from a newer version of the app.
    Newer,
    Failed,
}

impl From<String> for Trouble {
    fn from(_: String) -> Self {
        Self::Failed
    }
}

/// Whether this name in the folder of the areas is one of ours, and no area.
pub(super) fn passing(name: &str) -> bool {
    name == OUT || name.starts_with(IN)
}

impl Areas {
    fn room(&self, bytes: u64) -> Result<(), Trouble> {
        if bytes > self.phone().free { Err(Trouble::Full) } else { Ok(()) }
    }

    /// Writes an area into a file to give away. Slow. The file stays until [`Self::given`] or the next one.
    pub fn pack(&self, id: &str) -> Result<PathBuf, Trouble> {
        self.given();
        let area = self.list().into_iter().find(|a| a.id == id).ok_or(Trouble::Failed)?;
        self.room(area.bytes())?;
        let out = self.folder.join(OUT);
        fs::create_dir_all(&out).map_err(at(&out))?;
        let file = out.join(file_name(&area.name, "oroplotarea"));
        pack(&self.folder.join(id), Area::FILE, &file).inspect_err(|_| self.given())?;
        Ok(file)
    }

    /// The file of [`Self::pack`] is no longer needed.
    pub fn given(&self) {
        let _ = fs::remove_dir_all(self.folder.join(OUT));
    }

    /// Takes an area from the file of another phone, and returns its ID. Slow. One that is here already isn't
    /// kept twice. The file stays.
    pub fn receive(&self, file: &Path) -> Result<String, Trouble> {
        // Tiles are packed as they are, so the file is as large as what comes out.
        self.room(fs::metadata(file).map_err(at(file))?.len())?;
        let folder = self.folder.join(format!("{IN}{}", new_id()));
        let mut newer = false;
        let area = unpack(file, &folder, Area::FILE, |folder| check(folder, &mut newer));
        let area = area.map_err(|e| if newer { Trouble::Newer } else { e.into() })?;
        let same = |a: &Area| Area { id: a.id.clone(), name: a.name.clone(), ..area.clone() } == *a;
        if let Some(a) = self.list().iter().find(|a| same(a)) {
            let _ = fs::remove_dir_all(&folder);
            return Ok(a.id.clone());
        }
        // Not the other phone's ID: both may have changed the area since.
        let id = new_id();
        let place = self.folder.join(&id);
        fs::rename(&folder, &place).map_err(at(&place)).inspect_err(|_| drop(fs::remove_dir_all(&folder)))?;
        self.reopen(&id);
        Ok(id)
    }
}

/// Reads an area that came, and makes sure that all of it did.
fn check(folder: &Path, newer: &mut bool) -> Res<Area> {
    #[derive(Deserialize)]
    struct Version {
        version: u32,
    }
    let path = folder.join(Area::FILE);
    let text = fs::read(&path).map_err(at(&path))?;
    let broken = |e: serde_json::Error| format!("{}: {e}", path.display());
    let Version { version } = serde_json::from_slice(&text).map_err(broken)?;
    *newer = version > Area::VERSION;
    if *newer {
        return Err("a newer version".into());
    }
    let area: Area = serde_json::from_slice(&text).map_err(broken)?;
    area.shape.check()?;
    if area.layers.is_empty() {
        return Err("the area is empty".into());
    }
    for l in &area.layers {
        let path = folder.join(&l.file);
        // A name that leads out of the folder would show other files of the phone as tiles.
        if !matches!(Path::new(&l.file).components().collect::<Vec<_>>()[..], [Component::Normal(_)]) {
            return Err(format!("unsafe name: {}", l.file));
        }
        let length = fs::metadata(&path).map_err(at(&path))?.len();
        if length != l.bytes {
            return Err(format!("{}: {length} bytes instead of {}", l.file, l.bytes));
        }
        Reader::<File>::open(&path).map_err(|e| format!("{}: {e}", l.file))?;
    }
    Ok(area)
}
