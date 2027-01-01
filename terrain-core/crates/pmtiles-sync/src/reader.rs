//! Thread-safe PMTiles reader.

use std::collections::HashMap;
use std::ops::Range;
use std::path::Path;
use std::sync::{Arc, Mutex};

use crate::dir::Directory;
use crate::tileid::zxy_to_tile_id;
use crate::{corrupt, Compression, Error, Header, ReadAt, HEADER_LEN};

const MAX_DEPTH: usize = 4;
const LEAF_CACHE_CAP: usize = 1024;

/// Reader over any [`ReadAt`] source; usable concurrently through `&self`.
pub struct Reader<R: ReadAt> {
    source: R,
    header: Header,
    root: Directory,
    leaves: Mutex<HashMap<u64, Arc<Directory>>>,
}

impl Reader<std::fs::File> {
    /// Opens a PMTiles file.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, Error> {
        Self::new(std::fs::File::open(path)?)
    }
}

impl<R: ReadAt> Reader<R> {
    /// Reads and validates the header, then reads and decodes the root directory.
    pub fn new(source: R) -> Result<Self, Error> {
        let mut raw = [0u8; HEADER_LEN];
        source.read_exact_at(0, &mut raw)?;
        let header = Header::parse(&raw)?;
        if !matches!(
            header.internal_compression,
            Compression::None | Compression::Gzip
        ) {
            return Err(Error::UnsupportedCompression(header.internal_compression));
        }
        let root = Self::read_dir(
            &source,
            &header,
            header.root_dir_offset,
            header.root_dir_length,
        )?;
        Ok(Self {
            source,
            header,
            root,
            leaves: Mutex::default(),
        })
    }

    /// The archive header.
    pub fn header(&self) -> &Header {
        &self.header
    }

    fn read_bytes(source: &R, offset: u64, len: u64) -> Result<Vec<u8>, Error> {
        let len = usize::try_from(len).map_err(|_| corrupt("length too large"))?;
        let mut buf = vec![0; len];
        source.read_exact_at(offset, &mut buf)?;
        Ok(buf)
    }

    fn read_dir(source: &R, header: &Header, offset: u64, len: u64) -> Result<Directory, Error> {
        Directory::decode(
            header.internal_compression,
            Self::read_bytes(source, offset, len)?,
        )
    }

    fn leaf(&self, rel_offset: u64, len: u64) -> Result<Arc<Directory>, Error> {
        let offset = self
            .header
            .leaf_dirs_offset
            .checked_add(rel_offset)
            .ok_or_else(|| corrupt("leaf offset overflow"))?;
        let lock = || self.leaves.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(d) = lock().get(&offset) {
            return Ok(Arc::clone(d));
        }
        let dir = Arc::new(Self::read_dir(&self.source, &self.header, offset, len)?);
        let mut cache = lock();
        if cache.len() >= LEAF_CACHE_CAP {
            cache.clear();
        }
        cache.insert(offset, Arc::clone(&dir));
        Ok(dir)
    }

    /// Where the stored bytes of the tile `id` are in the archive, or `None` if it is absent.
    pub fn locate(&self, id: u64) -> Result<Option<Range<u64>>, Error> {
        let mut dir = None::<Arc<Directory>>;
        for _ in 0..=MAX_DEPTH {
            let current = dir.as_deref().unwrap_or(&self.root);
            let Some(&e) = current.find(id) else {
                return Ok(None);
            };
            if e.run_length == 0 {
                dir = Some(self.leaf(e.offset, e.length.into())?);
            } else if id - e.tile_id < u64::from(e.run_length) {
                let start = self.header.tile_data_offset.checked_add(e.offset);
                let end = start.and_then(|s| s.checked_add(e.length.into()));
                return match (start, end) {
                    (Some(start), Some(end)) => Ok(Some(start..end)),
                    _ => Err(corrupt("tile offset overflow")),
                };
            } else {
                return Ok(None);
            }
        }
        Err(corrupt("leaf directories nested too deeply"))
    }

    /// Returns the tile bytes, decompressed if the tile compression is gzip,
    /// or `Ok(None)` if the tile is absent.
    pub fn get_tile(&self, z: u8, x: u32, y: u32) -> Result<Option<Vec<u8>>, Error> {
        if z > 31 || u64::from(x) >= 1 << z || u64::from(y) >= 1 << z {
            return Ok(None);
        }
        let Some(at) = self.locate(zxy_to_tile_id(z, x, y))? else {
            return Ok(None);
        };
        let data = Self::read_bytes(&self.source, at.start, at.end - at.start)?;
        self.header.tile_compression.decompress(data).map(Some)
    }

    /// Returns the JSON metadata, decompressed.
    pub fn metadata(&self) -> Result<String, Error> {
        let h = &self.header;
        let raw = Self::read_bytes(&self.source, h.metadata_offset, h.metadata_length)?;
        let bytes = h.internal_compression.decompress(raw)?;
        String::from_utf8(bytes).map_err(|_| corrupt("metadata is not UTF-8"))
    }
}
