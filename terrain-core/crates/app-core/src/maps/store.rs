//! The maps on the phone. Each is a file of GeoJSON, which the map view draws from directly.

use super::{geojson, new_id, About, Format, Item, Map};
use crate::Res;
use engine::folder::{at, write_whole};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::RwLock;

/// Holds the ID of the shown map.
const SHOWN: &str = ".shown";
/// For files on their way to another app.
const OUT: &str = ".out";
/// For the track that is being recorded.
const TRACK: &str = ".track";

struct Entry {
    id: String,
    map: Map,
    about: Vec<About>,
}

impl Entry {
    fn new(id: String, map: Map) -> Self {
        let about = map.items.iter().map(Item::about).collect();
        Self { id, map, about }
    }

    fn brief(&self) -> Brief {
        let lines = self.about.iter().filter(|a| a.kind.is_line()).count();
        Brief { id: self.id.clone(), name: self.map.name.clone(), lines, places: self.about.len() - lines }
    }
}

/// A map in the list.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Brief {
    pub id: String,
    pub name: String,
    pub lines: usize,
    /// Places and areas.
    pub places: usize,
}

/// What the screens show of the maps.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Shelf {
    /// By name.
    pub maps: Vec<Brief>,
    /// The one that is shown; `None` only before [`Maps::begin`].
    pub shown: Option<Brief>,
    /// What is in it.
    pub items: Vec<About>,
    /// Its GeoJSON, which changed if `stamp` did.
    pub file: String,
    pub stamp: u64,
}

#[derive(Default)]
struct Inner {
    entries: Vec<Entry>,
    shown: String,
    stamp: u64,
    /// The name for a first map.
    first: String,
}

/// Each map is a file `<id>.json` in `folder`. What fails leaves everything as it was.
pub struct Maps {
    folder: PathBuf,
    inner: RwLock<Inner>,
}

impl Maps {
    /// Opens all maps. A damaged one is left out, not deleted.
    pub fn open(folder: &Path) -> Res<Self> {
        fs::create_dir_all(folder).map_err(at(folder))?;
        let mut entries = Vec::new();
        for e in fs::read_dir(folder).map_err(at(folder))? {
            let path = e.map_err(at(folder))?.path();
            let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
            let Some(id) = name.strip_suffix(".json").filter(|id| !id.starts_with('.')) else { continue };
            let Some(mut map) = fs::read_to_string(&path).ok().and_then(|t| geojson::read(&t).ok()) else { continue };
            map.items.retain_mut(|i| i.tidy());
            map.items.iter_mut().filter(|i| i.id.is_empty()).for_each(|i| i.id = new_id());
            entries.push(Entry::new(id.into(), map));
        }
        let shown = fs::read_to_string(folder.join(SHOWN)).unwrap_or_default();
        Ok(Self { folder: folder.into(), inner: RwLock::new(Inner { entries, shown, ..Inner::default() }) })
    }

    /// Makes the first map, named `first`, if there is none. Also later, when the last one is deleted.
    pub fn begin(&self, first: &str) -> Res<()> {
        self.inner.write().unwrap().first = first.into();
        self.never_empty()
    }

    fn never_empty(&self) -> Res<()> {
        let inner = self.inner.read().unwrap();
        let (first, empty) = (inner.first.clone(), inner.entries.is_empty());
        drop(inner);
        if empty && !first.is_empty() {
            self.create(Map { name: first, items: Vec::new() })?;
        }
        Ok(())
    }

    fn file(&self, id: &str) -> PathBuf {
        self.folder.join(format!("{id}.json"))
    }

    pub fn track_file(&self) -> PathBuf {
        self.folder.join(TRACK)
    }

    pub fn shelf(&self) -> Shelf {
        let inner = self.inner.read().unwrap();
        let mut maps: Vec<_> = inner.entries.iter().map(Entry::brief).collect();
        maps.sort_by_cached_key(|m| (m.name.to_lowercase(), m.id.clone()));
        let id = maps.iter().find(|m| m.id == inner.shown).or(maps.first()).map(|m| m.id.clone());
        let Some(entry) = id.and_then(|id| inner.entries.iter().find(|e| e.id == id)) else { return Shelf::default() };
        let file = self.file(&entry.id).to_string_lossy().into();
        Shelf { maps, shown: Some(entry.brief()), items: entry.about.clone(), file, stamp: inner.stamp }
    }

    pub fn show(&self, id: &str) -> Res<()> {
        write_whole(&self.folder.join(SHOWN), id)?;
        self.inner.write().unwrap().shown = id.into();
        Ok(())
    }

    /// Adds a map and returns its ID.
    pub fn create(&self, map: Map) -> Res<String> {
        let id = new_id();
        write_whole(&self.file(&id), &geojson::write(&map))?;
        self.inner.write().unwrap().entries.push(Entry::new(id.clone(), map));
        Ok(id)
    }

    /// Changes a map, on the disk first.
    fn change(&self, id: &str, change: impl FnOnce(&mut Map)) -> Res<()> {
        let mut inner = self.inner.write().unwrap();
        let entry = inner.entries.iter_mut().find(|e| e.id == id).ok_or("there is no such map")?;
        let mut map = entry.map.clone();
        change(&mut map);
        write_whole(&self.file(id), &geojson::write(&map))?;
        *entry = Entry::new(id.into(), map);
        inner.stamp += 1;
        Ok(())
    }

    pub fn rename(&self, id: &str, name: &str) -> Res<()> {
        self.change(id, |m| m.name = name.into())
    }

    pub fn add(&self, id: &str, items: Vec<Item>) -> Res<()> {
        self.change(id, |m| m.items.extend(items))
    }

    pub fn rename_item(&self, id: &str, item: &str, name: &str) -> Res<()> {
        self.change(id, |m| m.items.iter_mut().filter(|i| i.id == item).for_each(|i| i.name = name.into()))
    }

    pub fn delete_item(&self, id: &str, item: &str) -> Res<()> {
        self.change(id, |m| m.items.retain(|i| i.id != item))
    }

    /// A map, or one item of it as a map of its own.
    pub(super) fn copy(&self, id: &str, item: Option<&str>) -> Res<Map> {
        let inner = self.inner.read().unwrap();
        let map = &inner.entries.iter().find(|e| e.id == id).ok_or("there is no such map")?.map;
        let Some(item) = item else { return Ok(map.clone()) };
        let item = map.items.iter().find(|i| i.id == item).ok_or("there is no such thing in the map")?;
        Ok(Map { name: item.name.clone(), items: vec![item.clone()] })
    }

    /// Puts an item of the map `from` into the map `to`, and with `keep` leaves it in the old one too.
    pub fn hand_over(&self, from: &str, item: &str, to: &str, keep: bool) -> Res<()> {
        let mut items = self.copy(from, Some(item))?.items;
        if keep {
            items.iter_mut().for_each(|i| i.id = new_id());
        }
        // In this order, so that a crash between the two leaves it twice, not nowhere.
        self.add(to, items)?;
        if keep { Ok(()) } else { self.delete_item(from, item) }
    }

    pub fn delete(&self, id: &str) -> Res<()> {
        let file = self.file(id);
        fs::remove_file(&file).map_err(at(&file))?;
        self.inner.write().unwrap().entries.retain(|e| e.id != id);
        self.never_empty()
    }

    /// Writes a map, or one item of it, into a file to give away. The file stays until the next one.
    pub fn export(&self, id: &str, item: Option<&str>, format: Format) -> Res<PathBuf> {
        let (map, out) = (self.copy(id, item)?, self.folder.join(OUT));
        let _ = fs::remove_dir_all(&out);
        fs::create_dir_all(&out).map_err(at(&out))?;
        let file = out.join(format.file_name(&map.name));
        fs::write(&file, format.write(&map)).map_err(at(&file))?;
        Ok(file)
    }
}
