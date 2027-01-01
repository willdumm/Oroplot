//! An area from the first question to the finished folder.
mod common;
use app_core::areas::*;
use common::*;
use pmtiles_sync::Reader;
use std::path::Path;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;
use terrain::TileId;

fn choice(level: &str, layers: &[&str]) -> Choice {
    let layers = layers.iter().map(|s| s.to_string()).collect();
    Choice { id: "a1".into(), name: "Null Island".into(), level: level.into(), layers, saved: "2027-01-01".into() }
}

fn names(dir: &Path) -> Vec<String> {
    let mut all: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    all.sort();
    all
}

#[test]
fn saves_exactly_the_tiles_of_the_shape() {
    let ((net, planner), folder) = (Net::new(), temp("exact").join("a1"));
    let survey = planner.survey(&shape()).unwrap();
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
    let (net, planner) = Net::new();
    let s = planner.survey(&shape()).unwrap();
    let first = net.asked.swap(0, Relaxed);
    let size = |level| s.bytes("terrain", level);
    assert!(0 < size("light") && size("light") < size("standard") && size("standard") < size("fine"));
    assert_eq!(s.bytes("map", "light"), s.bytes("map", "fine"));
    let small = Shape::rect(-0.3, -0.2, 0.3, 0.2);
    planner.survey(&small).unwrap();
    assert_eq!((first, net.asked.load(Relaxed)), (6, 0), "each archive once, then nothing new");
    let job = s.job(choice("light", &["terrain"])).unwrap();
    assert_eq!(job.area.layers.iter().map(|l| &*l.id).collect::<Vec<_>>(), ["terrain"]);
    assert!(s.job(choice("light", &[])).is_err());
}

#[test]
fn goes_on_after_the_app_was_closed() {
    let ((net, planner), dir) = (Net::new(), temp("resume"));
    let folder = dir.join("a1");
    assert!(Download::resume(&folder).unwrap().is_none());
    let job = planner.survey(&shape()).unwrap().job(choice("fine", &["map", "terrain"])).unwrap();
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
    let ((net, planner), dir) = (Net::new(), temp("update"));
    let folder = dir.join("a1");
    let survey = planner.survey(&shape()).unwrap();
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
    let (net, planner) = Net::new();
    let (name, id) = ("map", TileId::new(9, 256, 255));
    let want = Ok(Some(tile(name, 9, 256, 255)));
    assert_eq!(planner.tile(name, id), want);
    let asked = net.asked.swap(0, Relaxed);
    assert_eq!(planner.tile(name, id), want);
    assert!(asked > 1 && net.asked.swap(0, Relaxed) == 1, "the index is kept");
    *net.version.lock().unwrap() = "v2";
    assert!(planner.tile(name, id).is_err());
    assert_eq!(planner.tile(name, id), want);
    assert_eq!(planner.tile("terrain", TileId::new(9, 256, 256)), Ok(None), "no archive there");
    assert_eq!(planner.tile("terrain", TileId::new(12, 0, 0)), Ok(None), "no such zoom");
}

#[test]
fn the_map_reads_saved_areas_and_else_the_network() {
    let (net, dir) = (Arc::new(Net::files()), temp("store"));
    let open = || Areas::open(&dir, CATALOG, net.clone()).unwrap();
    let areas = open();
    let survey = areas.planner().survey(&shape()).unwrap();
    areas.start(&survey, choice("standard", &["map", "terrain"])).unwrap();
    assert!(areas.start(&survey, Choice { id: "../x".into(), ..choice("light", &["map"]) }).is_err());
    let fetch = |areas: &Areas, some: usize| net.deliver(areas, some);
    assert_eq!(fetch(&areas, 1), [false]);
    assert_eq!((areas.list().len(), areas.loading()[0].area.name.as_str()), (0, "Null Island"));

    let areas = open();
    assert!(areas.loading()[0].progress.got > 0, "it goes on after a restart");
    assert_eq!(fetch(&areas, usize::MAX).iter().filter(|last| **last).count(), 1);
    assert!(areas.loading().is_empty());
    assert_eq!(areas.list()[0].id, "a1");

    let (inside, outside) = (TileId::new(9, 256, 256), TileId::new(9, 266, 266));
    let text = |areas: &Areas, id: TileId| areas.tile("map", id).unwrap().map(|b| b.to_vec());
    areas.set_phone(Phone { network: Network::None, ..Phone::default() });
    net.asked.store(0, Relaxed);
    assert_eq!((text(&areas, inside), text(&areas, outside)), (Some(tile("map", 9, 256, 256)), None));
    assert_eq!(net.asked.load(Relaxed), 0);
    assert!(areas.take_lost() && !areas.take_lost(), "one was not to be had");
    areas.set_phone(Phone::default());
    assert_eq!(text(&areas, outside), Some(tile("map", 9, 266, 266)));
    let asked = net.asked.load(Relaxed);
    assert_eq!(text(&areas, outside), Some(tile("map", 9, 266, 266)));
    assert_eq!(net.asked.load(Relaxed), asked, "kept");
    assert!(!areas.take_lost());

    areas.rename("a1", "Gulf").unwrap();
    assert_eq!(open().list()[0].name, "Gulf");
    areas.delete("a1").unwrap();
    assert!(areas.list().is_empty() && names(&dir).is_empty());
}
