//! All saved areas and downloads of the phone, and the tiles the map asks for.

use super::download::stamp;
use super::exchange::passing;
use super::{Area, ByteRange, Choice, Download, Fetch, Mode, Planner, Progress, Stop, Survey};
use crate::Res;
use engine::folder::{at, write_json};
use pmtiles_sync::Reader;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::fs::{self, File};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex, RwLock};
use terrain::source::decode_sized;
use terrain::tile::{mercator_x, mercator_y};
use terrain::{ElevationTile, Encoding, TerrainError, TileId, TileSource};

/// The layer that the elevation comes from.
const TERRAIN: &str = "terrain";
/// Online tiles to keep: the same elevation is asked for by the map, the contours and the slopes.
const RECENT: usize = 128;

struct Saved {
    area: Area,
    files: HashMap<String, Arc<Reader<File>>>,
}

/// A download as the list shows it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Loading {
    pub area: Area,
    pub progress: Progress,
    #[serde(default)]
    pub mode: Mode,
    pub stop: Option<Stop>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Network {
    Wifi,
    Mobile,
    None,
}

/// What the host says about the phone.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Phone {
    pub network: Network,
    /// Bytes that can still be stored.
    pub free: u64,
    /// The day, `2027-01-01`.
    pub today: String,
}

impl Default for Phone {
    fn default() -> Self {
        Self { network: Network::Wifi, free: u64::MAX, today: String::new() }
    }
}

/// A part of a download to fetch now.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Due {
    /// Names it for [`Areas::take`]. Another key means another request.
    pub key: String,
    pub range: ByteRange,
    /// Mobile data may be used.
    pub mobile: bool,
}

/// An online tile, locked while it is fetched, so that it is fetched once.
type Slot = Arc<Mutex<Option<Option<Arc<Vec<u8>>>>>>;

#[derive(Default)]
struct Recent {
    slots: HashMap<(String, TileId), Slot>,
    order: VecDeque<(String, TileId)>,
}

impl Recent {
    fn slot(&mut self, key: (String, TileId)) -> Slot {
        if let Some(s) = self.slots.get(&key) {
            return s.clone();
        }
        if self.order.len() >= RECENT {
            self.order.pop_front().map(|k| self.slots.remove(&k));
        }
        self.order.push_back(key.clone());
        self.slots.entry(key).or_default().clone()
    }
}

/// Each area is a folder in `folder`, named by its ID.
pub struct Areas {
    pub(super) folder: PathBuf,
    planner: Planner,
    phone: RwLock<Phone>,
    saved: RwLock<Vec<Saved>>,
    downloads: Mutex<BTreeMap<String, Arc<Download>>>,
    recent: Mutex<Recent>,
    /// A tile was asked for that may exist, but couldn't be had.
    lost: AtomicBool,
}

impl Areas {
    /// Opens all areas and goes on with unfinished downloads. A damaged area is left out, not deleted.
    pub fn open(folder: &Path, catalog_json: &str, net: Arc<dyn Fetch>) -> Res<Self> {
        fs::create_dir_all(folder).map_err(at(folder))?;
        let mut ids = Vec::new();
        for e in fs::read_dir(folder).map_err(at(folder))? {
            let name = e.map_err(at(folder))?.file_name().to_string_lossy().into_owned();
            if passing(&name) {
                // The app was closed while an area went or came.
                let _ = fs::remove_dir_all(folder.join(&name));
                continue;
            }
            ids.push([".part", ".old"].iter().find_map(|end| name.strip_suffix(end)).unwrap_or(&name).to_string());
        }
        ids.sort();
        ids.dedup();
        let (mut saved, mut downloads) = (Vec::new(), BTreeMap::new());
        for id in ids {
            let path = folder.join(&id);
            // First, because it also puts back an area that was being replaced.
            if let Ok(Some(d)) = Download::resume(&path) {
                downloads.insert(id, Arc::new(d));
            }
            saved.extend(Saved::open(&path));
        }
        let areas = Self {
            folder: folder.into(),
            planner: Planner::new(catalog_json, net)?,
            phone: RwLock::default(),
            saved: RwLock::new(saved),
            downloads: Mutex::new(downloads),
            recent: Mutex::default(),
            lost: AtomicBool::new(false),
        };
        let unfinished: Vec<_> = areas.downloads.lock().unwrap().keys().cloned().collect();
        for id in unfinished {
            let _ = areas.settle(&id);
        }
        Ok(areas)
    }

    pub fn planner(&self) -> &Planner {
        &self.planner
    }

    /// Without a network, what isn't saved counts as absent.
    pub fn set_phone(&self, phone: Phone) {
        let before = std::mem::replace(&mut *self.phone.write().unwrap(), phone.clone());
        if before.network != phone.network {
            self.planner.try_again();
        }
    }

    pub fn phone(&self) -> Phone {
        self.phone.read().unwrap().clone()
    }

    /// The saved areas, by name.
    pub fn list(&self) -> Vec<Area> {
        let mut all: Vec<_> = self.saved.read().unwrap().iter().map(|s| s.area.clone()).collect();
        all.sort_by(|a, b| (&a.name, &a.id).cmp(&(&b.name, &b.id)));
        all
    }

    pub fn loading(&self) -> Vec<Loading> {
        self.downloads.lock().unwrap().values().map(|d| Loading { area: d.area().clone(), progress: d.progress(), mode: d.mode(), stop: d.stopped() }).collect()
    }

    /// Starts a download, in place of an unfinished one with the same ID.
    pub fn start(&self, survey: &Survey, choice: Choice) -> Res<()> {
        let id = choice.id.clone();
        if id.is_empty() || !id.bytes().all(|b| b.is_ascii_alphanumeric() || b"-_".contains(&b)) {
            return Err("an area's ID has only letters, digits, - and _".into());
        }
        let job = survey.job(choice)?;
        let mut downloads = self.downloads.lock().unwrap();
        let download = Download::start(&self.folder.join(&id), job)?;
        downloads.insert(id, Arc::new(download));
        Ok(())
    }

    fn download(&self, id: &str) -> Res<Arc<Download>> {
        self.downloads.lock().unwrap().get(id).cloned().ok_or_else(|| "there is no such download".into())
    }

    /// Plans an area again with what its download was to have, for the newest files. Blocks while it asks the network.
    pub fn renew(&self, id: &str) -> Res<()> {
        let Area { id, name, shape, level, layers, .. } = self.download(id)?.area().clone();
        let layers = layers.into_iter().map(|l| l.id).collect();
        self.planner.forget();
        self.start(&self.planner.survey(&shape)?, Choice { id, name, level, layers, saved: self.phone().today })
    }

    pub fn set_mode(&self, id: &str, mode: Mode) -> Res<()> {
        self.download(id)?.set_mode(mode)
    }

    /// All parts to fetch, now or as soon as there is Wi-Fi. The host compares them with what it is fetching: it starts
    /// what is missing, and ends what is no longer here.
    pub fn due(&self) -> Vec<Due> {
        let free = self.phone().free;
        let downloads = self.downloads.lock().unwrap();
        let open = downloads.iter().filter(|(_, d)| d.mode() != Mode::Held && d.stopped().is_none() && d.progress().left() <= free);
        open.flat_map(|(id, d)| {
            let mobile = d.mode() == Mode::Mobile;
            d.wants().into_iter().map(move |(part, range)| Due { key: format!("{id}/{part}/{:x}/{}", stamp(&range), mobile as u8), range, mobile })
        })
        .collect()
    }

    /// Takes the answer to a part: HTTP status (0 if there was none), the version the server named, and the bytes in a
    /// file. After the last part the area takes its place, and the answer is true. [`Self::loading`] shows troubles.
    pub fn take(&self, key: &str, status: u16, etag: Option<&str>, file: &Path) -> bool {
        let mut words = key.split('/');
        let (Some(id), Some(part), Some(mark)) = (words.next(), words.next().and_then(|w| w.parse().ok()), words.next()) else { return false };
        let Ok(download) = self.download(id) else { return false }; // given up meanwhile
        let Some(range) = download.range(part).filter(|r| format!("{:x}", stamp(r)) == mark) else { return false };
        let whole = || fs::metadata(file).is_ok_and(|m| m.len() == range.length);
        match status {
            404 | 410 | 412 | 416 => download.stop(Stop::Changed),
            206 if etag != range.etag.as_deref() => download.stop(Stop::Changed),
            206 if whole() => {
                let written = fs::read(file).map_err(at(file)).and_then(|b| download.give(part, &b)).and_then(|_| self.settle(id));
                download.came(true);
                return written.unwrap_or_else(|_| {
                    download.stop(Stop::Write);
                    false
                });
            }
            _ => download.came(false),
        }
        false
    }

    /// Puts a download in its place if it has all its parts. If that fails, it can be tried again.
    pub fn settle(&self, id: &str) -> Res<bool> {
        let mut downloads = self.downloads.lock().unwrap();
        // Of two that bring the last parts at the same time, one finds nothing left to do.
        let Some(download) = downloads.get(id) else { return Ok(false) };
        let Progress { got, of } = download.progress();
        if got < of {
            return Ok(false);
        }
        download.finish()?;
        downloads.remove(id);
        drop(downloads);
        self.reopen(id);
        Ok(true)
    }

    /// Gives up a download, and leaves an older area as it is.
    pub fn cancel(&self, id: &str) -> Res<()> {
        let Some(download) = self.downloads.lock().unwrap().remove(id) else { return Ok(()) };
        download.cancel()
    }

    pub fn rename(&self, id: &str, name: &str) -> Res<()> {
        let mut saved = self.saved.write().unwrap();
        let s = saved.iter_mut().find(|s| s.area.id == id).ok_or("there is no such area")?;
        let area = Area { name: name.into(), ..s.area.clone() };
        write_json(&self.folder.join(id).join(Area::FILE), &area)?;
        s.area = area;
        Ok(())
    }

    /// Deletes an area and its download.
    pub fn delete(&self, id: &str) -> Res<()> {
        self.cancel(id)?;
        let mut saved = self.saved.write().unwrap();
        let Some(i) = saved.iter().position(|s| s.area.id == id) else { return Ok(()) };
        saved.remove(i);
        let folder = self.folder.join(id);
        fs::remove_dir_all(&folder).map_err(at(&folder))
    }

    pub(super) fn reopen(&self, id: &str) {
        let now = Saved::open(&self.folder.join(id));
        let mut saved = self.saved.write().unwrap();
        saved.retain(|s| s.area.id != id);
        saved.extend(now);
    }

    /// The saved areas that have this layer, each with its file, to read many tiles from.
    pub(crate) fn files(&self, layer: &str) -> Vec<(Area, Arc<Reader<File>>)> {
        self.saved.read().unwrap().iter().filter_map(|s| Some((s.area.clone(), s.files.get(layer)?.clone()))).collect()
    }

    /// The height of the ground in metres, as finely as it is known.
    pub(crate) fn height(self: &Arc<Self>, [lon, lat]: [f64; 2]) -> Option<f64> {
        let ground = Ground(self.clone());
        (0..=ground.max_zoom()).rev().find_map(|z| {
            let n = f64::from(1u32 << z);
            let (x, y) = (mercator_x(lon) * n, mercator_y(lat) * n);
            let tile = ground.fetch(TileId::new(z, x as u32, y as u32)).ok()??;
            let pixel = |v: f64| ((v.fract() * f64::from(tile.size)) as u32).min(tile.size - 1);
            Some(f64::from(tile.get(pixel(x), pixel(y)))).filter(|h| h.is_finite())
        })
    }

    /// A tile for the map, from the first area that has it, else from the network. `None` if neither has it.
    pub fn tile(&self, layer: &str, id: TileId) -> Res<Option<Arc<Vec<u8>>>> {
        for s in &*self.saved.read().unwrap() {
            // A damaged tile may still be online.
            if let Some(Ok(Some(bytes))) = s.files.get(layer).map(|f| f.get_tile(id.z, id.x, id.y)) {
                return Ok(Some(Arc::new(bytes)));
            }
        }
        if self.phone.read().unwrap().network == Network::None {
            self.lost.store(true, Relaxed);
            return Ok(None);
        }
        let slot = self.recent.lock().unwrap().slot((layer.into(), id));
        let mut slot = slot.lock().unwrap();
        if slot.is_none() {
            let tile = self.planner.tile(layer, id).inspect_err(|_| self.lost.store(true, Relaxed))?;
            *slot = Some(tile.map(Arc::new));
        }
        Ok(slot.clone().flatten())
    }

    /// Whether [`Self::tile`] was without an answer since the last call: then the map has gaps that may be filled now.
    pub fn take_lost(&self) -> bool {
        self.lost.swap(false, Relaxed)
    }
}

impl Saved {
    fn open(folder: &Path) -> Option<Self> {
        let area: Area = serde_json::from_slice(&fs::read(folder.join(Area::FILE)).ok()?).ok()?;
        let files = area.layers.iter().map(|l| Some((l.id.clone(), Arc::new(Reader::open(folder.join(&l.file)).ok()?)))).collect::<Option<_>>()?;
        // The folder is what counts, should it have been copied.
        let id = folder.file_name()?.to_string_lossy().into_owned();
        Some(Self { area: Area { id, ..area }, files })
    }
}

/// The elevation for contours, slopes and matching photos.
pub struct Ground(pub Arc<Areas>);

impl TileSource for Ground {
    fn min_zoom(&self) -> u8 {
        0
    }

    fn max_zoom(&self) -> u8 {
        self.0.planner.max_zoom(TERRAIN)
    }

    fn tile_size(&self) -> u32 {
        512
    }

    fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError> {
        let bytes = self.0.tile(TERRAIN, id).map_err(TerrainError::Config)?;
        bytes.map(|b| decode_sized(&b, Encoding::default(), id, self.tile_size())).transpose()
    }
}
