//! From a shape to the tiles, their sizes and the ranges to fetch.

use super::download::{FileJob, Job, RangeJob};
use super::fetch::{side_by_side, Fetch, Fetched, Gate};
use super::{cover, Area, ByteRange, Catalog, Layer, SavedLayer, Shape, Source};
use crate::Res;
use pmtiles_sync::{cut, zxy_to_tile_id, Reader, Sparse, Stored, TileType, WriterOptions};
use std::collections::{HashMap, HashSet};
use std::ops::Range;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use terrain::TileId;

/// The PMTiles format puts header and first directory in here.
const START: Range<u64> = 0..16384;
/// Bytes read in vain to save requests, as `pmtiles extract` does.
const EXTRA: f64 = 0.05;
/// So that an interrupted download loses little, and a range fits into memory.
const LONGEST: u64 = 8 << 20;

/// Time between two tries for the map while the network doesn't answer.
const REST: Duration = Duration::from_secs(5);

/// More rounds than an index is deep: then something is wrong with it.
const ROUNDS: usize = 8;

/// What can be said from the parts of the archives' indexes that are here.
enum Answer<T> {
    Ready(T),
    /// Parts to fetch before asking again.
    Need(Vec<ByteRange>),
}

#[derive(Default)]
struct Archive {
    bytes: Arc<Sparse>,
    started: bool,
    absent: bool,
    etag: Option<String>,
    reader: Option<Arc<Reader<Arc<Sparse>>>>,
}

/// Knows the online archives, and keeps what it has read of their indexes: resizing a shape asks for little more.
/// Blocks while it fetches.
pub struct Planner {
    catalog: Catalog,
    net: Arc<dyn Fetch>,
    /// The same network, for [`Self::tile`].
    gate: Gate,
    archives: Mutex<HashMap<String, Archive>>,
}

struct Found {
    zoom: u8,
    tile: Stored,
}

/// The tiles of one shape, for all levels and layers.
pub struct Survey {
    shape: Shape,
    layers: Vec<(Layer, WriterOptions, Vec<Found>)>,
    /// What [`Stored::source`] counts: address and version.
    sources: Vec<(String, Option<String>)>,
}

/// What the user wants to have.
#[derive(Debug, Clone)]
pub struct Choice {
    pub id: String,
    pub name: String,
    pub level: String,
    pub layers: Vec<String>,
    /// Today, for the list of areas.
    pub saved: String,
}

impl Planner {
    pub fn new(catalog_json: &str, net: Arc<dyn Fetch>) -> Res<Self> {
        let catalog = serde_json::from_str(catalog_json).map_err(|e| format!("layers: {e}"))?;
        let gate = Gate::new(Arc::clone(&net), REST);
        Ok(Self { catalog, net, gate, archives: Mutex::default() })
    }

    /// The phone is on another network now, which may answer.
    pub fn try_again(&self) {
        self.gate.open();
    }

    /// Asks until the index parts that `ask` needs are here.
    fn until_ready<T>(&self, net: &dyn Fetch, ask: impl Fn() -> Res<Answer<T>>) -> Res<T> {
        for _ in 0..ROUNDS {
            let need = match ask()? {
                Answer::Ready(t) => return Ok(t),
                Answer::Need(need) => need,
            };
            side_by_side(&need, |q| match net.fetch(q)? {
                Fetched::Part { bytes, etag } => self.give(q, bytes, etag),
                Fetched::Absent => {
                    self.archives.lock().unwrap().entry(q.url.clone()).or_default().absent = true;
                    Ok(())
                }
            })?;
        }
        Err("the index of an online map never ends".into())
    }

    /// Reads the indexes anew from now on.
    pub fn forget(&self) {
        self.archives.lock().unwrap().clear();
    }

    /// The IDs of the layers that may be downloaded.
    pub fn layers(&self) -> impl Iterator<Item = &str> {
        self.catalog.layers.iter().map(|l| &*l.id)
    }

    pub fn max_zoom(&self, layer: &str) -> u8 {
        let sources = self.catalog.layers.iter().filter(|l| l.id == layer).flat_map(|l| &l.sources);
        sources.map(|s| s.to).max().unwrap_or(0)
    }

    /// One tile as the map wants it, or `None` if there is none.
    pub fn tile(&self, layer: &str, id: TileId) -> Res<Option<Vec<u8>>> {
        let layer = self.catalog.layers.iter().find(|l| l.id == layer).ok_or("there is no such layer")?;
        let Some(source) = layer.sources.iter().find(|s| (s.from..=s.to).contains(&id.z)) else { return Ok(None) };
        let (url, tile) = (address(source, id.z, id.x, id.y), [(id.z, zxy_to_tile_id(id.z, id.x, id.y))]);
        let found = self.until_ready(&self.gate, || {
            let mut archives = self.archives.lock().unwrap();
            let a = archives.entry(url.clone()).or_default();
            if a.absent {
                return Ok(Answer::Ready(None));
            }
            Ok(match a.locate(&url, &tile, 0)? {
                Some((reader, found)) => Answer::Ready(found.into_iter().next().map(|f| (f.tile.at, a.etag.clone(), reader.header().tile_compression))),
                None => Answer::Need(a.queries(&url)),
            })
        })?;
        let Some((at, etag, compression)) = found else { return Ok(None) };
        let range = ByteRange { url: url.clone(), etag, offset: at.start, length: at.end - at.start };
        match self.gate.fetch(&range)? {
            Fetched::Part { bytes, etag } if etag == range.etag && bytes.len() as u64 == range.length => {
                compression.decompress(bytes).map(Some).map_err(|e| format!("{url}: {e}"))
            }
            // The archive was replaced: its index has to be read again.
            _ => {
                self.archives.lock().unwrap().remove(&url);
                Err(format!("{url} changed"))
            }
        }
    }

    /// What kind of tiles any archive has, and its metadata.
    pub fn look_into(&self, url: &str) -> Res<(TileType, String)> {
        let found = self.until_ready(&*self.net, || {
            let mut archives = self.archives.lock().unwrap();
            let a = archives.entry(url.into()).or_default();
            if a.absent {
                return Err(format!("{url} isn't there"));
            }
            let Some((reader, _)) = a.locate(url, &[], 0)? else { return Ok(Answer::Need(a.queries(url))) };
            let mut need = Vec::new();
            let metadata = a.metadata(url, &reader, &mut need)?;
            Ok(if need.is_empty() { Answer::Ready((reader.header().tile_type, metadata)) } else { Answer::Need(need) })
        });
        self.archives.lock().unwrap().remove(url); // it isn't one of ours
        found
    }

    /// Takes a part of an index. `etag` is the version the server names; a new one drops what is known of the old.
    fn give(&self, q: &ByteRange, bytes: Vec<u8>, etag: Option<String>) -> Res<()> {
        let got = bytes.len() as u64;
        // Only the start of a small archive may be shorter than asked.
        if got > q.length || (got < q.length && q.offset != START.start) {
            return Err(format!("{}: {got} bytes came instead of {}", q.url, q.length));
        }
        let mut archives = self.archives.lock().unwrap();
        let a = archives.entry(q.url.clone()).or_default();
        if a.started && a.etag != etag {
            *a = Archive::default();
            if q.offset != START.start {
                return Ok(()); // the next survey starts over with this archive
            }
        }
        (a.started, a.etag) = (true, etag);
        a.bytes.add(q.offset, bytes);
        Ok(())
    }

    /// Looks up all tiles that any level of detail needs.
    pub fn survey(&self, shape: &Shape) -> Res<Survey> {
        self.until_ready(&*self.net, || self.look_up(shape))
    }

    fn look_up(&self, shape: &Shape) -> Res<Answer<Survey>> {
        let mut archives = self.archives.lock().unwrap();
        let (mut need, mut sources, mut layers) = (Vec::new(), Vec::new(), Vec::new());
        for layer in &self.catalog.layers {
            let (mut found, mut options) = (Vec::new(), None);
            for (url, tiles) in by_archive(layer, shape)? {
                let a = archives.entry(url.clone()).or_default();
                if a.absent {
                    continue;
                }
                match a.locate(&url, &tiles, sources.len())? {
                    Some((reader, tiles)) => {
                        let h = reader.header();
                        let like = (h.tile_type, h.tile_compression);
                        match &options {
                            None => {
                                options = Some(WriterOptions {
                                    tile_type: h.tile_type,
                                    tile_compression: h.tile_compression,
                                    metadata: a.metadata(&url, &reader, &mut need)?,
                                    ..Default::default()
                                })
                            }
                            Some(o) if (o.tile_type, o.tile_compression) != like => {
                                return Err(format!("{url} has another kind of tiles"))
                            }
                            _ => {}
                        }
                        sources.push((url, a.etag.clone()));
                        found.extend(tiles);
                    }
                    None => need.extend(a.queries(&url)),
                }
            }
            if let Some(o) = options {
                let widest = layer.zooms.iter().map(|z| z.beyond_km).fold(0.0, f64::max);
                layers.push((layer.clone(), WriterOptions { bounds: Some(shape.bounds(widest)), ..o }, found));
            }
        }
        if need.is_empty() {
            return Ok(Answer::Ready(Survey { shape: shape.clone(), layers, sources }));
        }
        Ok(Answer::Need(need))
    }
}

impl Archive {
    /// The tiles that exist, or nothing when more of the index is needed.
    #[allow(clippy::type_complexity)]
    fn locate(&mut self, url: &str, tiles: &[(u8, u64)], source: usize) -> Res<Option<(Arc<Reader<Arc<Sparse>>>, Vec<Found>)>> {
        let found = self.try_locate(url, tiles, source);
        if found.is_err() {
            *self = Self::default(); // so that trying again can help
        }
        found
    }

    #[allow(clippy::type_complexity)]
    fn try_locate(&mut self, url: &str, tiles: &[(u8, u64)], source: usize) -> Res<Option<(Arc<Reader<Arc<Sparse>>>, Vec<Found>)>> {
        let broken = |e| format!("{url}: {e}");
        let reader = match &self.reader {
            Some(r) => Arc::clone(r),
            None => match Reader::new(Arc::clone(&self.bytes)) {
                Ok(r) => Arc::clone(self.reader.insert(Arc::new(r))),
                Err(e) if e.is_missing() => return Ok(None),
                Err(e) => return Err(broken(e)),
            },
        };
        let (mut found, mut missing) = (Vec::new(), false);
        for &(zoom, id) in tiles {
            match reader.locate(id) {
                Ok(Some(at)) => found.push(Found { zoom, tile: Stored { id, source, at } }),
                Ok(None) => {}
                Err(e) if e.is_missing() => missing = true,
                Err(e) => return Err(broken(e)),
            }
        }
        Ok((!missing).then_some((reader, found)))
    }

    fn metadata(&self, url: &str, reader: &Reader<Arc<Sparse>>, need: &mut Vec<ByteRange>) -> Res<String> {
        match reader.metadata() {
            Err(e) if e.is_missing() => {
                need.extend(self.queries(url));
                Ok(String::new())
            }
            other => other.map_err(|e| format!("{url}: {e}")),
        }
    }

    /// What was missing, with neighbors in one range.
    fn queries(&self, url: &str) -> Vec<ByteRange> {
        let missed = self.bytes.take_missed();
        let missed = if self.started { missed } else { vec![START] };
        let mut joined: Vec<Range<u64>> = Vec::new();
        for r in missed {
            match joined.last_mut() {
                Some(l) if r.start <= l.end => l.end = l.end.max(r.end),
                _ => joined.push(r),
            }
        }
        joined.into_iter().map(|r| ByteRange { url: url.into(), etag: self.etag.clone(), offset: r.start, length: r.end - r.start }).collect()
    }
}

/// The tiles `(zoom, ID)` of a layer, by the address of the archive that would have them.
fn by_archive(layer: &Layer, shape: &Shape) -> Res<Vec<(String, Vec<(u8, u64)>)>> {
    let mut out: Vec<(String, Vec<_>)> = Vec::new();
    let mut place: HashMap<String, usize> = HashMap::new();
    for zooms in &layer.zooms {
        for z in zooms.from..=zooms.to {
            let Some(source) = layer.sources.iter().find(|s| (s.from..=s.to).contains(&z)) else { continue };
            for (x, y) in cover(shape, z, zooms.beyond_km)? {
                let i = *place.entry(address(source, z, x, y)).or_insert_with_key(|url| {
                    out.push((url.clone(), Vec::new()));
                    out.len() - 1
                });
                out[i].1.push((z, zxy_to_tile_id(z, x, y)));
            }
        }
    }
    Ok(out)
}

fn address(s: &Source, z: u8, x: u32, y: u32) -> String {
    match s.per {
        Some(per) => {
            let up = z.saturating_sub(per);
            s.url.replace("{x}", &(x >> up).to_string()).replace("{y}", &(y >> up).to_string())
        }
        None => s.url.clone(),
    }
}

impl Survey {
    fn tiles<'a>(layer: &Layer, found: &'a [Found], level: &str) -> impl Iterator<Item = &'a Stored> {
        let most = layer.levels.get(level).copied().unwrap_or(u8::MAX);
        found.iter().filter(move |f| f.zoom <= most).map(|f| &f.tile)
    }

    /// Size of a layer, without its small index.
    pub fn bytes(&self, layer: &str, level: &str) -> u64 {
        let mut seen = HashSet::new();
        let of = self.layers.iter().filter(|(l, ..)| l.id == layer).flat_map(|(l, _, found)| Self::tiles(l, found, level));
        of.filter(|t| seen.insert((t.source, t.at.start))).map(|t| t.at.end - t.at.start).sum()
    }

    /// Everything to fetch for a choice.
    pub fn job(&self, choice: Choice) -> Res<Job> {
        let (mut files, mut ranges, mut layers) = (Vec::new(), Vec::new(), Vec::new());
        for (layer, options, found) in self.layers.iter().filter(|(l, ..)| choice.layers.contains(&l.id)) {
            let tiles: Vec<_> = Self::tiles(layer, found, &choice.level).cloned().collect();
            if tiles.is_empty() {
                continue;
            }
            let cut = cut(tiles, options, EXTRA, LONGEST).map_err(|e| e.to_string())?;
            ranges.extend(cut.fetches.into_iter().map(|f| {
                let (url, etag) = self.sources[f.source].clone();
                let pieces = f.pieces.iter().map(|p| [p.from, p.length, p.to]).collect();
                RangeJob { at: ByteRange { url, etag, offset: f.range.start, length: f.range.end - f.range.start }, file: files.len(), pieces }
            }));
            layers.push(SavedLayer {
                id: layer.id.clone(),
                file: layer.file.clone(),
                bytes: cut.length,
                attribution: layer.attribution.clone(),
            });
            files.push(FileJob { name: layer.file.clone(), head: cut.head, length: cut.length });
        }
        if files.is_empty() {
            return Err("there is nothing to download here".into());
        }
        let Choice { id, name, level, saved, .. } = choice;
        let area = Area { version: Area::VERSION, id, name, shape: self.shape.clone(), level, saved, layers };
        Ok(Job { area, files, ranges })
    }
}
