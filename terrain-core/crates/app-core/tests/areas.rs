//! An area from the first question to the finished folder, with made-up archives in place of the network.
use app_core::areas::*;
use pmtiles_sync::*;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

const CATALOG: &str = r#"{"layers": [
 {"id": "map", "file": "basemap.pmtiles", "attribution": "M", "zooms": [{"from": 0, "to": 5, "beyond_km": 150}, {"from": 6, "to": 9}],
  "sources": [{"url": "map", "from": 0, "to": 9}]},
 {"id": "terrain", "file": "dem.pmtiles", "attribution": "T", "levels": {"light": 8, "standard": 9, "fine": 10},
  "zooms": [{"from": 5, "to": 7, "beyond_km": 150}, {"from": 8, "to": 8, "beyond_km": 10}, {"from": 9, "to": 10}],
  "sources": [{"url": "world", "from": 0, "to": 8}, {"url": "fine-{x}-{y}", "from": 9, "to": 10, "per": 6}]}
]}"#;

/// Around the corner of four z6 tiles, one of which has no archive of its own.
fn shape() -> Shape {
    Shape { corners: vec![[-0.8, 0.5], [0.9, 0.6], [0.7, -0.9], [-0.6, -0.7]], rect: false }
}

fn tile(name: &str, z: u8, x: u32, y: u32) -> Vec<u8> {
    format!("{name} {z}/{x}/{y} ").repeat(3 + (x + y) as usize % 50).into_bytes()
}

/// All tiles of `zooms` near the middle of the world that `has` allows.
fn archive(name: &str, zooms: std::ops::RangeInclusive<u8>, kind: TileType, has: impl Fn(u8, u32, u32) -> bool) -> Vec<u8> {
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

struct Net(HashMap<String, Vec<u8>>);

impl Net {
    fn new() -> Self {
        let mut all = HashMap::from([
            ("map".to_string(), archive("map", 0..=9, TileType::Mvt, |_, _, _| true)),
            ("world".to_string(), archive("world", 0..=8, TileType::Webp, |_, _, _| true)),
        ]);
        for (px, py) in [(31, 31), (32, 31), (31, 32)] {
            let name = format!("fine-{px}-{py}");
            all.insert(name.clone(), archive(&name, 9..=10, TileType::Webp, |z, x, y| (x >> (z - 6), y >> (z - 6)) == (px, py)));
        }
        Self(all)
    }

    fn get(&self, r: &ByteRange) -> Option<Vec<u8>> {
        let all = self.0.get(&r.url)?;
        Some(all[r.offset as usize..all.len().min((r.offset + r.length) as usize)].to_vec())
    }

    /// Answers until the survey is ready; also returns the number of requests.
    fn survey(&self, planner: &Planner, shape: &Shape) -> (Survey, usize) {
        let mut asked = 0;
        for _ in 0..8 {
            let need = match planner.survey(shape).unwrap() {
                Answer::Ready(s) => return (s, asked),
                Answer::Need(need) => need,
            };
            asked += need.len();
            for q in need {
                match self.get(&q) {
                    Some(b) => planner.give(&q, b, Some("v1".into())).unwrap(),
                    None => planner.absent(&q.url),
                }
            }
        }
        panic!("it keeps asking")
    }

    fn fetch(&self, d: &Download, count: usize) {
        for (id, w) in d.wants().into_iter().rev().take(count) {
            assert_eq!(w.etag.as_deref(), Some("v1"));
            d.give(id, &self.get(&w).unwrap()).unwrap();
        }
    }
}

fn choice(level: &str, layers: &[&str]) -> Choice {
    let layers = layers.iter().map(|s| s.to_string()).collect();
    Choice { id: "a1".into(), name: "Null Island".into(), level: level.into(), layers, saved: "2027-01-01".into() }
}

/// A new empty folder for one test.
fn temp(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("areas-{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn names(dir: &Path) -> Vec<String> {
    let mut all: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    all.sort();
    all
}

#[test]
fn saves_exactly_the_tiles_of_the_shape() {
    let (net, planner, folder) = (Net::new(), Planner::new(CATALOG).unwrap(), temp("exact").join("a1"));
    let (survey, _) = net.survey(&planner, &shape());
    let job = survey.job(choice("fine", &["map", "terrain"])).unwrap();
    let d = Download::start(&folder, job).unwrap();
    net.fetch(&d, usize::MAX);
    let area = d.finish().unwrap();
    assert_eq!(names(&folder), ["area.json", "basemap.pmtiles", "dem.pmtiles"]);
    assert_eq!(serde_json::from_slice::<Area>(&std::fs::read(folder.join("area.json")).unwrap()).unwrap(), area);

    let map = Reader::open(folder.join("basemap.pmtiles")).unwrap();
    assert_eq!(map.metadata().unwrap(), r#"{"of":"map"}"#);
    for (x, y) in (240..272).flat_map(|x| (240..272).map(move |y| (x, y))) {
        let want = cover(&shape(), 9, 0.0).unwrap().contains(&(x, y)).then(|| tile("map", 9, x, y));
        assert_eq!(map.get_tile(9, x, y).unwrap(), want, "9/{x}/{y}");
    }
    let dem = Reader::open(folder.join("dem.pmtiles")).unwrap();
    for (z, km) in [(7, 150.0), (8, 10.0), (9, 0.0), (10, 0.0)] {
        for (x, y) in cover(&shape(), z, km).unwrap() {
            let name = if z < 9 { "world".into() } else { format!("fine-{}-{}", x >> (z - 6), y >> (z - 6)) };
            let want = (name != "fine-32-32").then(|| tile(&name, z, x, y));
            assert_eq!(dem.get_tile(z, x, y).unwrap(), want, "{z}/{x}/{y}");
        }
    }
    let bytes = survey.bytes("terrain", "fine");
    let size = std::fs::metadata(folder.join("dem.pmtiles")).unwrap().len();
    assert!(size > bytes && size < bytes + 2000, "{size} for {bytes}");
}

#[test]
fn sizes_follow_the_choice_and_resizing_asks_for_less() {
    let (net, planner) = (Net::new(), Planner::new(CATALOG).unwrap());
    let (s, first) = net.survey(&planner, &shape());
    let size = |level| s.bytes("terrain", level);
    assert!(0 < size("light") && size("light") < size("standard") && size("standard") < size("fine"));
    assert_eq!(s.bytes("map", "light"), s.bytes("map", "fine"));
    let small = Shape::rect(-0.3, -0.2, 0.3, 0.2);
    let (_, again) = net.survey(&planner, &small);
    assert_eq!((first, again), (6, 0), "each archive once, then nothing new");
    let job = s.job(choice("light", &["terrain"])).unwrap();
    assert_eq!(job.area.layers.iter().map(|l| &*l.id).collect::<Vec<_>>(), ["terrain"]);
    assert!(s.job(choice("light", &[])).is_err());
}

#[test]
fn goes_on_after_the_app_was_closed() {
    let (net, planner, dir) = (Net::new(), Planner::new(CATALOG).unwrap(), temp("resume"));
    let folder = dir.join("a1");
    assert!(Download::resume(&folder).unwrap().is_none());
    let job = net.survey(&planner, &shape()).0.job(choice("fine", &["map", "terrain"])).unwrap();
    let d = Download::start(&folder, job).unwrap();
    let all = d.wants().len();
    assert!(d.give(0, b"short").is_err());
    net.fetch(&d, 2);
    let so_far = d.progress();
    assert!(0 < so_far.got && so_far.got < so_far.of);
    drop(d);
    // A line that was cut off must not count.
    let list = dir.join("a1.part/done.txt");
    std::fs::write(&list, std::fs::read_to_string(&list).unwrap() + "0").unwrap();

    let d = Download::resume(&folder).unwrap().unwrap();
    assert_eq!((d.wants().len(), d.progress()), (all - 2, so_far));
    assert!(!folder.exists());
    net.fetch(&d, usize::MAX);
    d.finish().unwrap();
    assert_eq!(names(&dir), ["a1"]);
    let map = Reader::open(folder.join("basemap.pmtiles")).unwrap();
    assert_eq!(map.get_tile(0, 0, 0).unwrap(), Some(tile("map", 0, 0, 0)));
}

#[test]
fn an_update_keeps_the_old_area_until_it_is_whole() {
    let (net, planner, dir) = (Net::new(), Planner::new(CATALOG).unwrap(), temp("update"));
    let folder = dir.join("a1");
    let survey = net.survey(&planner, &shape()).0;
    let start = |level| Download::start(&folder, survey.job(choice(level, &["terrain"])).unwrap()).unwrap();
    let level = || serde_json::from_slice::<Area>(&std::fs::read(folder.join("area.json")).unwrap()).unwrap().level;
    let d = start("light");
    net.fetch(&d, usize::MAX);
    d.finish().unwrap();

    let d = start("fine");
    net.fetch(&d, 1);
    assert!(d.finish().is_err());
    assert_eq!(level(), "light");
    Download::resume(&folder).unwrap().unwrap().cancel().unwrap();
    assert_eq!(names(&dir), ["a1"]);

    let d = start("fine");
    net.fetch(&d, usize::MAX);
    // As if the app was stopped between moving the old one away and the new one in.
    std::fs::rename(&folder, dir.join("a1.old")).unwrap();
    drop(d);
    let d = Download::resume(&folder).unwrap().unwrap();
    assert_eq!(level(), "light");
    d.finish().unwrap();
    assert_eq!((level().as_str(), names(&dir)), ("fine", vec!["a1".to_string()]));
}

#[test]
fn a_new_version_of_an_archive_starts_over() {
    let (net, planner) = (Net::new(), Planner::new(CATALOG).unwrap());
    net.survey(&planner, &shape());
    let query = |offset, length| ByteRange { url: "map".into(), etag: None, offset, length };
    assert!(planner.give(&query(500, 11), vec![1; 10], Some("v1".into())).is_err());
    planner.give(&query(500, 10), vec![1; 10], Some("v2".into())).unwrap();
    let Answer::Need(need) = planner.survey(&shape()).unwrap() else { panic!("it kept the old index") };
    assert_eq!(need, [query(0, 16384)]);
}
