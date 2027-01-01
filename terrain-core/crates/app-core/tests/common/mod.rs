//! Made-up archives in place of the network.
#![allow(dead_code)]
use app_core::areas::*;
use pmtiles_sync::{write_archive, Compression, TileType, WriterOptions};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex};

pub const CATALOG: &str = r#"{"layers": [
 {"id": "map", "file": "basemap.pmtiles", "attribution": "M", "zooms": [{"from": 0, "to": 5, "beyond_km": 150}, {"from": 6, "to": 9}],
  "sources": [{"url": "map", "from": 0, "to": 9}]},
 {"id": "terrain", "file": "dem.pmtiles", "attribution": "T", "levels": {"light": 8, "standard": 9, "fine": 10},
  "zooms": [{"from": 5, "to": 7, "beyond_km": 150}, {"from": 8, "to": 8, "beyond_km": 10}, {"from": 9, "to": 10}],
  "sources": [{"url": "world", "from": 0, "to": 8}, {"url": "fine-{x}-{y}", "from": 9, "to": 10, "per": 6}]}
]}"#;

/// Around the corner of four z6 tiles, one of which has no archive of its own.
pub fn shape() -> Shape {
    Shape { corners: vec![[-0.8, 0.5], [0.9, 0.6], [0.7, -0.9], [-0.6, -0.7]], rect: false }
}

pub fn tile(name: &str, z: u8, x: u32, y: u32) -> Vec<u8> {
    format!("{name} {z}/{x}/{y} ").repeat(3 + (x + y) as usize % 50).into_bytes()
}

/// All tiles of `zooms` near the middle of the world that `has` allows.
pub fn archive(name: &str, zooms: std::ops::RangeInclusive<u8>, kind: TileType, has: impl Fn(u8, u32, u32) -> bool) -> Vec<u8> {
    let mut tiles = Vec::new();
    for z in zooms {
        let (n, half) = (1u32 << z, 1u32 << z >> 1);
        for x in half.saturating_sub(12)..(half + 12).min(n) {
            tiles.extend((half.saturating_sub(12)..(half + 12).min(n)).filter(|&y| has(z, x, y)).map(|y| ((z, x, y), tile(name, z, x, y))));
        }
    }
    let gzip = if kind == TileType::Mvt { Compression::Gzip } else { Compression::None };
    let opts = WriterOptions { tile_type: kind, tile_compression: gzip, max_root_entries: 50, metadata: format!("{{\"of\":\"{name}\"}}"), ..Default::default() };
    let mut out = Vec::new();
    write_archive(&mut out, tiles, &opts).unwrap();
    out
}

pub struct Net {
    pub files: HashMap<String, Vec<u8>>,
    pub asked: AtomicUsize,
    pub down: AtomicBool,
    pub version: Mutex<&'static str>,
}

impl Fetch for Net {
    fn fetch(&self, r: &ByteRange) -> Result<Fetched, String> {
        self.asked.fetch_add(1, Relaxed);
        if self.down.load(Relaxed) {
            return Err("no signal".into());
        }
        let etag = Some(self.version.lock().unwrap().to_string());
        Ok(self.get(r).map_or(Fetched::Absent, |bytes| Fetched::Part { bytes, etag }))
    }
}

impl Net {
    pub fn new() -> (Arc<Self>, Planner) {
        let net = Arc::new(Self::files());
        let planner = Planner::new(CATALOG, net.clone()).unwrap();
        (net, planner)
    }

    pub fn files() -> Self {
        let mut all = HashMap::from([
            ("map".to_string(), archive("map", 0..=9, TileType::Mvt, |_, _, _| true)),
            ("world".to_string(), archive("world", 0..=8, TileType::Webp, |_, _, _| true)),
        ]);
        for (px, py) in [(31, 31), (32, 31), (31, 32)] {
            let name = format!("fine-{px}-{py}");
            all.insert(name.clone(), archive(&name, 9..=10, TileType::Webp, |z, x, y| (x >> (z - 6), y >> (z - 6)) == (px, py)));
        }
        Self { files: all, asked: AtomicUsize::new(0), down: AtomicBool::new(false), version: Mutex::new("v1") }
    }

    pub fn get(&self, r: &ByteRange) -> Option<Vec<u8>> {
        let all = self.files.get(&r.url)?;
        Some(all[r.offset as usize..all.len().min((r.offset + r.length) as usize)].to_vec())
    }

    /// Answers the first parts that are due, as the phone's own downloads would.
    pub fn deliver(&self, areas: &Areas, some: usize) -> Vec<bool> {
        let file = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("part-{}-{:?}", std::process::id(), std::thread::current().id()));
        let due = areas.due().into_iter().take(some);
        due.map(|d| {
            std::fs::write(&file, self.get(&d.range).unwrap()).unwrap();
            areas.take(&d.key, 206, Some(*self.version.lock().unwrap()), &file)
        })
        .collect()
    }

    pub fn fetch(&self, d: &Download, count: usize) {
        for (id, w) in d.wants().into_iter().rev().take(count) {
            assert_eq!(w.etag.as_deref(), Some("v1"));
            d.give(id, &self.get(&w).unwrap()).unwrap();
        }
    }
}

/// A new empty folder for one test.
pub fn temp(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("areas-{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}
