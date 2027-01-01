//! A small synchronous, thread-safe PMTiles v3 reader and writer.
//!
//! Supports `none` and `gzip` compression; other codecs yield
//! [`Error::UnsupportedCompression`].

mod cut;
mod dir;
mod reader;
mod source;
mod tileid;
mod writer;

use std::io::Read;

pub use cut::{cut, Cut, Fetch, Piece, Stored};
pub use reader::Reader;
pub use source::{MemSource, ReadAt, Sparse};
pub use tileid::{tile_id_to_zxy, zxy_to_tile_id};
pub use writer::{write_archive, WriterOptions};

/// Size in bytes of the fixed PMTiles v3 header.
pub const HEADER_LEN: usize = 127;

/// Errors produced by this crate.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// Underlying I/O failure (including reads past the end of the source).
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// The first 7 bytes are not `PMTiles`.
    #[error("invalid PMTiles magic")]
    InvalidMagic,
    /// The archive version is not 3.
    #[error("unsupported PMTiles version {0}")]
    UnsupportedVersion(u8),
    /// A compression scheme other than none or gzip was requested.
    #[error("unsupported compression {0:?}")]
    UnsupportedCompression(Compression),
    /// The archive contents are malformed.
    #[error("corrupt archive: {0}")]
    Corrupt(String),
}

pub(crate) fn corrupt(msg: impl Into<String>) -> Error {
    Error::Corrupt(msg.into())
}

/// Compression scheme of directories, metadata or tiles.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Compression {
    Unknown,
    None,
    Gzip,
    Brotli,
    Zstd,
}

impl Compression {
    fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::None,
            2 => Self::Gzip,
            3 => Self::Brotli,
            4 => Self::Zstd,
            _ => Self::Unknown,
        }
    }

    fn to_u8(self) -> u8 {
        self as u8
    }

    /// Decompresses `data`; only `None` and `Gzip` are supported.
    pub(crate) fn decompress(self, data: Vec<u8>) -> Result<Vec<u8>, Error> {
        match self {
            Self::None => Ok(data),
            Self::Gzip => {
                let mut out = Vec::with_capacity(data.len() * 2);
                flate2::read::GzDecoder::new(data.as_slice())
                    .read_to_end(&mut out)
                    .map_err(|e| corrupt(format!("gzip: {e}")))?;
                Ok(out)
            }
            other => Err(Error::UnsupportedCompression(other)),
        }
    }

    /// Compresses `data`; only `None` and `Gzip` are supported.
    pub(crate) fn compress(self, data: &[u8]) -> Result<Vec<u8>, Error> {
        use std::io::Write;
        match self {
            Self::None => Ok(data.to_vec()),
            Self::Gzip => {
                let mut enc =
                    flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
                enc.write_all(data)?;
                Ok(enc.finish()?)
            }
            other => Err(Error::UnsupportedCompression(other)),
        }
    }
}

/// Kind of data stored in tiles.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TileType {
    Unknown,
    Mvt,
    Png,
    Jpeg,
    Webp,
    Avif,
}

impl Error {
    /// A [`Sparse`] source lacks the bytes; it knows which.
    pub fn is_missing(&self) -> bool {
        matches!(self, Self::Io(e) if e.kind() == std::io::ErrorKind::WouldBlock)
    }
}

impl TileType {
    fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Mvt,
            2 => Self::Png,
            3 => Self::Jpeg,
            4 => Self::Webp,
            5 => Self::Avif,
            _ => Self::Unknown,
        }
    }
}

/// Decoded PMTiles v3 header. Longitudes and latitudes are in degrees.
#[derive(Debug, Clone, PartialEq)]
pub struct Header {
    pub root_dir_offset: u64,
    pub root_dir_length: u64,
    pub metadata_offset: u64,
    pub metadata_length: u64,
    pub leaf_dirs_offset: u64,
    pub leaf_dirs_length: u64,
    pub tile_data_offset: u64,
    pub tile_data_length: u64,
    pub addressed_tiles_count: u64,
    pub tile_entries_count: u64,
    pub tile_contents_count: u64,
    pub clustered: bool,
    pub internal_compression: Compression,
    pub tile_compression: Compression,
    pub tile_type: TileType,
    pub min_zoom: u8,
    pub max_zoom: u8,
    pub min_lon: f64,
    pub min_lat: f64,
    pub max_lon: f64,
    pub max_lat: f64,
    pub center_zoom: u8,
    pub center_lon: f64,
    pub center_lat: f64,
}

const E7: f64 = 1e7;

impl Header {
    /// Parses and validates the magic and version of a 127-byte header.
    pub fn parse(b: &[u8; HEADER_LEN]) -> Result<Self, Error> {
        if &b[..7] != b"PMTiles" {
            return Err(Error::InvalidMagic);
        }
        if b[7] != 3 {
            return Err(Error::UnsupportedVersion(b[7]));
        }
        let u64_at = |i: usize| u64::from_le_bytes(b[i..i + 8].try_into().unwrap());
        let deg_at = |i: usize| i32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as f64 / E7;
        Ok(Self {
            root_dir_offset: u64_at(8),
            root_dir_length: u64_at(16),
            metadata_offset: u64_at(24),
            metadata_length: u64_at(32),
            leaf_dirs_offset: u64_at(40),
            leaf_dirs_length: u64_at(48),
            tile_data_offset: u64_at(56),
            tile_data_length: u64_at(64),
            addressed_tiles_count: u64_at(72),
            tile_entries_count: u64_at(80),
            tile_contents_count: u64_at(88),
            clustered: b[96] == 1,
            internal_compression: Compression::from_u8(b[97]),
            tile_compression: Compression::from_u8(b[98]),
            tile_type: TileType::from_u8(b[99]),
            min_zoom: b[100],
            max_zoom: b[101],
            min_lon: deg_at(102),
            min_lat: deg_at(106),
            max_lon: deg_at(110),
            max_lat: deg_at(114),
            center_zoom: b[118],
            center_lon: deg_at(119),
            center_lat: deg_at(123),
        })
    }

    /// Serializes the header to its 127-byte wire form.
    pub fn to_bytes(&self) -> [u8; HEADER_LEN] {
        let mut b = [0u8; HEADER_LEN];
        b[..7].copy_from_slice(b"PMTiles");
        b[7] = 3;
        let u64s = [
            self.root_dir_offset,
            self.root_dir_length,
            self.metadata_offset,
            self.metadata_length,
            self.leaf_dirs_offset,
            self.leaf_dirs_length,
            self.tile_data_offset,
            self.tile_data_length,
            self.addressed_tiles_count,
            self.tile_entries_count,
            self.tile_contents_count,
        ];
        for (i, v) in u64s.iter().enumerate() {
            b[8 + 8 * i..16 + 8 * i].copy_from_slice(&v.to_le_bytes());
        }
        b[96] = self.clustered as u8;
        b[97] = self.internal_compression.to_u8();
        b[98] = self.tile_compression.to_u8();
        b[99] = self.tile_type as u8;
        b[100] = self.min_zoom;
        b[101] = self.max_zoom;
        b[118] = self.center_zoom;
        let degs = [
            (102, self.min_lon),
            (106, self.min_lat),
            (110, self.max_lon),
            (114, self.max_lat),
            (119, self.center_lon),
            (123, self.center_lat),
        ];
        for (i, d) in degs {
            b[i..i + 4].copy_from_slice(&((d * E7).round() as i32).to_le_bytes());
        }
        b
    }
}
