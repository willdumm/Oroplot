//! Cutting an archive out of two others, as a host that only fetches ranges.
use pmtiles_sync::*;
use std::sync::Arc;

type Tile = ((u8, u32, u32), Vec<u8>);

/// Zoom `z` whole; every fifth tile has the same content.
fn zoom(z: u8) -> Vec<Tile> {
    let n = 1u32 << z;
    let text = |x, y| if (x + y) % 5 == 0 { "sea".into() } else { format!("{z}-{x}-{y} ").repeat(1 + (x * 7 + y) as usize % 9) };
    (0..n).flat_map(|x| (0..n).map(move |y| ((z, x, y), text(x, y).into_bytes()))).collect()
}

fn archive(tiles: Vec<Tile>, max_root_entries: usize) -> Vec<u8> {
    let mut out = Vec::new();
    let opts = WriterOptions { tile_type: TileType::Mvt, tile_compression: Compression::Gzip, max_root_entries, ..Default::default() };
    write_archive(&mut out, tiles, &opts).unwrap();
    out
}

fn part(all: &[u8], r: std::ops::Range<u64>) -> Vec<u8> {
    all[r.start as usize..r.end as usize].to_vec()
}

/// Opens `all` and finds `ids`, fetching what is missed; also returns how many rounds that took.
fn find(all: &[u8], source: usize, ids: &[u64]) -> (Vec<Stored>, usize) {
    let sparse = Arc::new(Sparse::default());
    for round in 1.. {
        let found = Reader::new(Arc::clone(&sparse)).and_then(|r| {
            let found: Vec<_> = ids.iter().map(|&id| r.locate(id).map(|at| at.map(|at| Stored { id, source, at }))).collect();
            found.into_iter().collect::<Result<Vec<_>, _>>()
        });
        match found {
            Ok(tiles) => return (tiles.into_iter().flatten().collect(), round),
            Err(e) => assert!(e.is_missing(), "{e}"),
        }
        for r in sparse.take_missed() {
            sparse.add(r.start, part(all, r));
        }
    }
    unreachable!()
}

fn assemble(cut: &Cut, sources: &[&[u8]]) -> Vec<u8> {
    let mut out = vec![0; cut.length as usize];
    out[..cut.head.len()].copy_from_slice(&cut.head);
    for f in cut.fetches.iter().rev() {
        let bytes = part(sources[f.source], f.range.clone());
        for p in &f.pieces {
            out[p.to as usize..(p.to + p.length) as usize].copy_from_slice(&part(&bytes, p.from..p.from + p.length));
        }
    }
    out
}

#[test]
fn cut_from_two_archives() {
    let (coarse, fine) = ([zoom(3), zoom(4)].concat(), zoom(5));
    let (a, b) = (archive(coarse.clone(), 20), archive(fine.clone(), 1000));
    let wanted = |&((z, x, y), _): &&Tile| (x + 2 * y) < 9 << (z - 3);
    let ids = |t: &[Tile]| t.iter().filter(wanted).map(|&((z, x, y), _)| zxy_to_tile_id(z, x, y)).collect::<Vec<_>>();
    let (mut tiles, rounds) = find(&a, 0, &ids(&coarse));
    assert_eq!(rounds, 4, "header, root, all leaves at once, done");
    tiles.extend(find(&b, 1, &ids(&fine)).0);
    let opts = WriterOptions { tile_type: TileType::Mvt, tile_compression: Compression::Gzip, ..Default::default() };

    let mut counts = Vec::new();
    for (extra, longest) in [(0.0, u64::MAX), (0.05, u64::MAX), (0.05, 300)] {
        let cut = cut(tiles.clone(), &opts, extra, longest).unwrap();
        let (read, needed) = cut.fetches.iter().fold((0, 0), |(r, n), f| {
            (r + f.range.end - f.range.start, n + f.pieces.iter().map(|p| p.length).sum::<u64>())
        });
        assert_eq!(needed, cut.length - cut.head.len() as u64);
        assert!(read as f64 <= needed as f64 * (1.0 + extra));
        assert!(cut.fetches.iter().all(|f| f.range.end - f.range.start <= longest));
        counts.push(cut.fetches.len());

        let r = Reader::new(assemble(&cut, &[&a, &b])).unwrap();
        for t in coarse.iter().chain(&fine) {
            let ((z, x, y), data) = t;
            assert_eq!(r.get_tile(*z, *x, *y).unwrap().as_ref(), wanted(&t).then_some(data), "{z}/{x}/{y}");
        }
        assert_eq!((r.header().min_zoom, r.header().max_zoom), (3, 5));
    }
    assert!(counts[1] < counts[0] && counts[2] > counts[1], "{counts:?}");
}

#[test]
fn a_tile_twice_is_refused() {
    let t = Stored { id: 7, source: 0, at: 10..20 };
    assert!(cut(vec![t.clone(), t], &WriterOptions::default(), 0.0, 100).is_err());
}
