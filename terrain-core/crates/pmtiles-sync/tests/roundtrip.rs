use std::sync::Arc;

use pmtiles_sync::*;

type Tile = ((u8, u32, u32), Vec<u8>);

fn payload(z: u8, x: u32, y: u32) -> Vec<u8> {
    format!("tile-{z}-{x}-{y}").repeat(5).into_bytes()
}

/// All tiles of zooms 0..=3 plus the first `extra` tiles of zoom 4.
fn tile_set(extra: u32) -> Vec<Tile> {
    let mut v = Vec::new();
    for z in 0..=4u8 {
        for x in 0..1u32 << z {
            for y in 0..1u32 << z {
                if z < 4 || x * 16 + y < extra {
                    v.push(((z, x, y), payload(z, x, y)));
                }
            }
        }
    }
    v
}

fn build(tiles: Vec<Tile>, opts: &WriterOptions) -> Vec<u8> {
    let mut out = Vec::new();
    write_archive(&mut out, tiles, opts).unwrap();
    out
}

fn check_all(r: &Reader<Vec<u8>>, tiles: &[Tile]) {
    for ((z, x, y), data) in tiles {
        assert_eq!(
            r.get_tile(*z, *x, *y).unwrap().as_ref(),
            Some(data),
            "{z}/{x}/{y}"
        );
    }
}

#[test]
fn round_trip_all_compression_combos() {
    let tiles = tile_set(40);
    let present: std::collections::HashSet<_> = tiles.iter().map(|t| t.0).collect();
    for ic in [Compression::None, Compression::Gzip] {
        for tc in [Compression::None, Compression::Gzip] {
            let opts = WriterOptions {
                tile_type: TileType::Webp,
                internal_compression: ic,
                tile_compression: tc,
                metadata: r#"{"name":"t"}"#.into(),
                ..Default::default()
            };
            let r = Reader::new(build(tiles.clone(), &opts)).unwrap();
            let h = r.header();
            assert_eq!(h.internal_compression, ic);
            assert_eq!(h.tile_compression, tc);
            assert_eq!(h.tile_type, TileType::Webp);
            assert!(h.clustered);
            assert_eq!((h.min_zoom, h.max_zoom), (0, 4));
            assert_eq!(r.metadata().unwrap(), r#"{"name":"t"}"#);
            check_all(&r, &tiles);
            for (z, x, y) in [(4, 15, 15), (4, 3, 0), (5, 0, 0), (2, 4, 0), (40, 0, 0)] {
                if !present.contains(&(z, x, y)) {
                    assert_eq!(r.get_tile(z, x, y).unwrap(), None);
                }
            }
        }
    }
}

#[test]
fn header_bounds_and_center() {
    let bytes = build(vec![((0, 0, 0), vec![1])], &WriterOptions::default());
    let h = Reader::new(bytes).unwrap().header().clone();
    assert!((h.min_lon + 180.0).abs() < 1e-6 && (h.max_lon - 180.0).abs() < 1e-6);
    assert!((h.max_lat - 85.0511287).abs() < 1e-5 && (h.min_lat + 85.0511287).abs() < 1e-5);
    assert!(h.center_lon.abs() < 1e-6 && h.center_lat.abs() < 1e-6);
}

#[test]
fn leaf_directories() {
    let tiles = tile_set(200 - 85);
    assert_eq!(tiles.len(), 200);
    for ic in [Compression::None, Compression::Gzip] {
        let opts = WriterOptions {
            internal_compression: ic,
            max_root_entries: 4,
            ..Default::default()
        };
        let r = Reader::new(build(tiles.clone(), &opts)).unwrap();
        assert!(r.header().leaf_dirs_length > 0);
        check_all(&r, &tiles);
        assert_eq!(r.get_tile(4, 15, 15).unwrap(), None);
        assert_eq!(r.get_tile(5, 0, 0).unwrap(), None);
    }
}

#[test]
fn run_length_dedupe() {
    let same = vec![7u8; 100];
    let mut tiles: Vec<Tile> = (0..8)
        .flat_map(|x| (0..8).map(move |y| ((3u8, x, y), vec![7u8; 100])))
        .collect();
    tiles.push(((0, 0, 0), same.clone()));
    tiles.push(((1, 0, 0), b"other".to_vec()));
    let r = Reader::new(build(tiles.clone(), &WriterOptions::default())).unwrap();
    let h = r.header();
    assert_eq!(h.addressed_tiles_count, 66);
    assert_eq!(h.tile_contents_count, 2);
    assert!(h.tile_entries_count < 5, "runs should collapse entries");
    assert_eq!(h.tile_data_length, 105);
    check_all(&r, &tiles);
    assert_eq!(r.get_tile(2, 0, 0).unwrap(), None);
}

#[test]
fn concurrent_reads() {
    let tiles = tile_set(100);
    let opts = WriterOptions {
        max_root_entries: 4,
        tile_compression: Compression::Gzip,
        ..Default::default()
    };
    let r = Reader::new(Arc::<[u8]>::from(build(tiles.clone(), &opts))).unwrap();
    std::thread::scope(|s| {
        for t in 0..8 {
            let (r, tiles) = (&r, &tiles);
            s.spawn(move || {
                for i in 0..tiles.len() * 3 {
                    let ((z, x, y), data) = &tiles[(i * (t + 1) * 7) % tiles.len()];
                    assert_eq!(r.get_tile(*z, *x, *y).unwrap().as_ref(), Some(data));
                }
            });
        }
    });
}

#[test]
fn file_source() {
    let path = std::env::temp_dir().join(format!("pmtiles-sync-{}.pmtiles", std::process::id()));
    let tiles = tile_set(0);
    std::fs::write(&path, build(tiles.clone(), &WriterOptions::default())).unwrap();
    let r = Reader::open(&path).unwrap();
    for ((z, x, y), data) in &tiles {
        assert_eq!(r.get_tile(*z, *x, *y).unwrap().as_ref(), Some(data));
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn error_cases() {
    let good = build(tile_set(0), &WriterOptions::default());

    let mut bad = good.clone();
    bad[0] = b'X';
    assert!(matches!(Reader::new(bad), Err(Error::InvalidMagic)));

    let mut bad = good.clone();
    bad[7] = 2;
    assert!(matches!(
        Reader::new(bad),
        Err(Error::UnsupportedVersion(2))
    ));

    let mut bad = good.clone();
    bad[97] = 4;
    assert!(matches!(
        Reader::new(bad),
        Err(Error::UnsupportedCompression(Compression::Zstd))
    ));

    assert!(matches!(
        Reader::new(good[..50].to_vec()),
        Err(Error::Io(_))
    ));
    assert!(matches!(
        Reader::new(good[..130].to_vec()),
        Err(Error::Io(_))
    ));

    // Header and directories intact but tile data cut off.
    let r = Reader::new(good[..good.len() - 10].to_vec()).unwrap();
    let last = tile_set(0).pop().unwrap().0;
    let results: Vec<_> = tile_set(0)
        .iter()
        .map(|t| r.get_tile(t.0 .0, t.0 .1, t.0 .2))
        .collect();
    assert!(
        results.iter().any(|r| matches!(r, Err(Error::Io(_)))),
        "{last:?}"
    );

    let opts = WriterOptions {
        tile_compression: Compression::Zstd,
        ..Default::default()
    };
    assert!(matches!(
        write_archive(Vec::new(), tile_set(0), &opts),
        Err(Error::UnsupportedCompression(Compression::Zstd))
    ));
}

#[test]
#[ignore = "needs TERRAPIC_PMTILES pointing at a real archive"]
fn real_archive() {
    let Ok(path) = std::env::var("TERRAPIC_PMTILES") else {
        return;
    };
    let r = Reader::open(path).unwrap();
    let h = r.header();
    println!("{h:#?}");
    let z = h.center_zoom;
    let n = (1u64 << z) as f64;
    let x = ((h.center_lon + 180.0) / 360.0 * n).floor() as u32;
    let lat = h.center_lat.to_radians();
    let y = ((1.0 - lat.tan().asinh() / std::f64::consts::PI) / 2.0 * n).floor() as u32;
    let tile = r.get_tile(z, x, y).unwrap();
    println!("tile {z}/{x}/{y}: {:?} bytes", tile.as_ref().map(Vec::len));
}
