//! PMTiles v3 archive writer.

use std::collections::HashMap;
use std::hash::Hash;
use std::io::Write;

use crate::dir::{Directory, Entry};
use crate::tileid::{tile_id_to_zxy, zxy_to_tile_id};
use crate::{corrupt, Compression, Error, Header, TileType, HEADER_LEN};

/// Options for [`write_archive`]. Unset zoom, bounds and center values are
/// derived from the tiles.
#[derive(Debug, Clone)]
pub struct WriterOptions {
    pub tile_type: TileType,
    /// Compression for directories and metadata (`None` or `Gzip`).
    pub internal_compression: Compression,
    /// Compression applied to each tile (`None` or `Gzip`).
    pub tile_compression: Compression,
    /// If there are more entries than this, tiles go into leaf directories of
    /// this many entries each, and the root holds one entry per leaf.
    pub max_root_entries: usize,
    /// JSON metadata string.
    pub metadata: String,
    pub min_zoom: Option<u8>,
    pub max_zoom: Option<u8>,
    /// `[min_lon, min_lat, max_lon, max_lat]` in degrees.
    pub bounds: Option<[f64; 4]>,
    /// `(lon, lat, zoom)`; defaults to the bounds center at the minimum zoom.
    pub center: Option<(f64, f64, u8)>,
}

impl Default for WriterOptions {
    fn default() -> Self {
        Self {
            tile_type: TileType::Unknown,
            internal_compression: Compression::Gzip,
            tile_compression: Compression::None,
            max_root_entries: 16384,
            metadata: "{}".into(),
            min_zoom: None,
            max_zoom: None,
            bounds: None,
            center: None,
        }
    }
}

/// Web Mercator `[west, south, east, north]` of a tile, in degrees.
fn tile_bounds(z: u8, x: u32, y: u32) -> [f64; 4] {
    let n = (1u64 << z) as f64;
    let lon = |x: f64| x / n * 360.0 - 180.0;
    let lat = |y: f64| {
        (std::f64::consts::PI * (1.0 - 2.0 * y / n))
            .sinh()
            .atan()
            .to_degrees()
    };
    [
        lon(x as f64),
        lat(y as f64 + 1.0),
        lon(x as f64 + 1.0),
        lat(y as f64),
    ]
}

/// Writes a clustered PMTiles v3 archive. Tiles are sorted by tile ID and
/// identical contents are stored once; consecutive IDs with identical contents
/// share one entry with a run length. The archive is assembled in memory.
pub fn write_archive<W: Write>(
    mut out: W,
    tiles: impl IntoIterator<Item = ((u8, u32, u32), Vec<u8>)>,
    opts: &WriterOptions,
) -> Result<(), Error> {
    for c in [opts.internal_compression, opts.tile_compression] {
        if !matches!(c, Compression::None | Compression::Gzip) {
            return Err(Error::UnsupportedCompression(c));
        }
    }

    let mut prepared = Vec::new();
    for ((z, x, y), data) in tiles {
        if z > 31 || u64::from(x) >= 1 << z || u64::from(y) >= 1 << z {
            return Err(corrupt(format!("invalid tile {z}/{x}/{y}")));
        }
        prepared.push((
            zxy_to_tile_id(z, x, y),
            opts.tile_compression.compress(&data)?,
        ));
    }
    prepared.sort_unstable_by_key(|t| t.0);
    let layout = Layout::new(prepared.iter().map(|(id, bytes)| (*id, bytes.as_slice(), bytes.len())))?;
    out.write_all(&layout.head(opts)?)?;
    for i in layout.stored {
        out.write_all(&prepared[i].1)?;
    }
    Ok(())
}

/// Where the tiles of an archive go: each content once, in the order of the tile IDs.
pub(crate) struct Layout {
    entries: Vec<Entry>,
    /// The tiles, by position in the input, whose contents are stored, in order and without gaps.
    pub stored: Vec<usize>,
    pub data_length: u64,
    tiles: u64,
}

impl Layout {
    /// From `(tile ID, content, length)`, sorted by ID. Equal `content` is stored once.
    pub fn new<K: Hash + Eq>(tiles: impl Iterator<Item = (u64, K, usize)>) -> Result<Self, Error> {
        let mut out = Self { entries: Vec::new(), stored: Vec::new(), data_length: 0, tiles: 0 };
        let mut seen: HashMap<K, (u64, u32)> = HashMap::new();
        for (i, (id, content, length)) in tiles.enumerate() {
            let length = u32::try_from(length).map_err(|_| corrupt("tile larger than 4 GiB"))?;
            let at = *seen.entry(content).or_insert_with(|| {
                let offset = out.data_length;
                out.data_length += u64::from(length);
                out.stored.push(i);
                (offset, length)
            });
            out.tiles += 1;
            match out.entries.last_mut() {
                Some(l) if l.tile_id + u64::from(l.run_length) == id && (l.offset, l.length) == at => l.run_length += 1,
                Some(l) if l.tile_id + u64::from(l.run_length) > id => {
                    return Err(corrupt(format!("duplicate or unsorted tile id {id}")))
                }
                _ => out.entries.push(Entry { tile_id: id, offset: at.0, length: at.1, run_length: 1 }),
            }
        }
        Ok(out)
    }

    /// Everything before the tile data: header, directories and metadata.
    pub fn head(&self, opts: &WriterOptions) -> Result<Vec<u8>, Error> {
        let entries = &self.entries;
        let mut extent: Option<([f64; 4], u8, u8)> = None;
        for (z, x, y) in entries.iter().flat_map(|e| (0..u64::from(e.run_length)).map(|i| tile_id_to_zxy(e.tile_id + i))) {
            let b = tile_bounds(z, x, y);
            let (e, lo, hi) = extent.unwrap_or((b, z, z));
            let bounds = [e[0].min(b[0]), e[1].min(b[1]), e[2].max(b[2]), e[3].max(b[3])];
            extent = Some((bounds, lo.min(z), hi.max(z)));
        }

        let ic = opts.internal_compression;
        let (root, leaves) = if entries.len() <= opts.max_root_entries {
            (
                Directory {
                    entries: entries.clone(),
                }
                .encode(ic)?,
                Vec::new(),
            )
        } else {
            let mut leaves = Vec::new();
            let mut root = Vec::new();
            for chunk in entries.chunks(opts.max_root_entries.max(1)) {
                let bytes = Directory {
                    entries: chunk.to_vec(),
                }
                .encode(ic)?;
                root.push(Entry {
                    tile_id: chunk[0].tile_id,
                    offset: leaves.len() as u64,
                    length: u32::try_from(bytes.len()).map_err(|_| corrupt("leaf too large"))?,
                    run_length: 0,
                });
                leaves.extend_from_slice(&bytes);
            }
            (Directory { entries: root }.encode(ic)?, leaves)
        };
        let metadata = ic.compress(opts.metadata.as_bytes())?;

        let (derived_bounds, lo, hi) = extent.unwrap_or(([0.0; 4], 0, 0));
        let [min_lon, min_lat, max_lon, max_lat] = opts.bounds.unwrap_or(derived_bounds);
        let min_zoom = opts.min_zoom.unwrap_or(lo);
        let (center_lon, center_lat, center_zoom) = opts.center.unwrap_or((
            (min_lon + max_lon) / 2.0,
            (min_lat + max_lat) / 2.0,
            min_zoom,
        ));

        let root_dir_offset = HEADER_LEN as u64;
        let metadata_offset = root_dir_offset + root.len() as u64;
        let leaf_dirs_offset = metadata_offset + metadata.len() as u64;
        let tile_data_offset = leaf_dirs_offset + leaves.len() as u64;
        let header = Header {
            root_dir_offset,
            root_dir_length: root.len() as u64,
            metadata_offset,
            metadata_length: metadata.len() as u64,
            leaf_dirs_offset,
            leaf_dirs_length: leaves.len() as u64,
            tile_data_offset,
            tile_data_length: self.data_length,
            addressed_tiles_count: self.tiles,
            tile_entries_count: entries.len() as u64,
            tile_contents_count: self.stored.len() as u64,
            clustered: true,
            internal_compression: ic,
            tile_compression: opts.tile_compression,
            tile_type: opts.tile_type,
            min_zoom,
            max_zoom: opts.max_zoom.unwrap_or(hi),
            min_lon,
            min_lat,
            max_lon,
            max_lat,
            center_zoom,
            center_lon,
            center_lat,
        };
    Ok([&header.to_bytes()[..], &root, &metadata, &leaves].concat())
    }
}
