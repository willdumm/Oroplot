use super::*;
use std::fs;
use std::path::PathBuf;

const GPX: &str = r#"<?xml version="1.0"?>
<!-- <a> comment first -->
<gpx version="1.1" creator="Watch" xmlns="http://www.topografix.com/GPX/1/1">
 <metadata><name>Skyline &amp; back</name></metadata>
 <wpt lat="46.80" lon="-121.73"><ele>2059</ele><name>Panorama Point</name><cmt>windy</cmt></wpt>
 <rte><name>Plan</name><rtept lat="46.78" lon="-121.74"/><rtept lat="46.79" lon="-121.73"/></rte>
 <trk><extensions><tp:x>1</tp:x></extensions>
  <trkseg><trkpt lat="46.78" lon="-121.74"><ele>1600</ele><time>2026-07-04T18:00:00Z</time></trkpt>
   <trkpt lat="46.79" lon="-121.74"><ele>1603</ele><time>2026-07-04T18:20:00Z</time></trkpt>
   <trkpt lat="46.80" lon="-121.74"><ele>1700</ele><time>2026-07-04T18:40:00Z</time></trkpt></trkseg>
  <trkseg><trkpt lat="46.81" lon="-121.74"><ele>1650</ele><time>2026-07-04T19:00:00+00:00</time></trkpt>
   <trkpt lat="46.80" lon="-121.74"><ele>1680</ele><time>2026-07-04T21:01:00+02:00</time></trkpt></trkseg>
  <trkseg><trkpt lat="46.81" lon="-121.74"/></trkseg></trk>
</gpx>"#;

const KML: &str = r##"<kml xmlns="http://earth.google.com/kml/2.1"><Document><name>Tour</name>
 <Style id="n"><LineStyle><color>ff0080ff</color></LineStyle></Style>
 <StyleMap id="m"><Pair><key>highlight</key><styleUrl>#h</styleUrl></Pair><Pair><key>normal</key><styleUrl>#n</styleUrl></Pair></StyleMap>
 <Folder><Placemark><name>Ridge</name><description><![CDATA[<b>steep</b>]]></description><styleUrl>#m</styleUrl>
  <LineString><coordinates> -121.7,46.7,0
   -121.8,46.8,0 </coordinates></LineString></Placemark>
 <Placemark><name>Lake</name><Style><PolyStyle><color>7f00ff00</color></PolyStyle></Style><Polygon>
  <outerBoundaryIs><LinearRing><coordinates>0,0 1,0 1,1 0,1 0,0</coordinates></LinearRing></outerBoundaryIs>
  <innerBoundaryIs><LinearRing><coordinates>0.2,0.2 0.4,0.2 0.4,0.4 0.2,0.2</coordinates></LinearRing></innerBoundaryIs></Polygon></Placemark></Folder>
 <Placemark><gx:Track><when>2026-07-04T18:00:00Z</when><when>2026-07-04T19:00:00Z</when>
  <gx:coord>-121.7 46.7 1000</gx:coord><gx:coord>-121.8 46.8 1100</gx:coord></gx:Track></Placemark></Document></kml>"##;

fn temp(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("oroplot-maps-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn read_bytes(name: &str, bytes: &[u8]) -> crate::Res<Map> {
    let file = temp(&new_id()).join("file");
    fs::write(&file, bytes).unwrap();
    read(&file, name)
}

fn names(map: &Map) -> Vec<(&str, Kind)> {
    map.items.iter().map(|i| (&*i.name, i.kind)).collect()
}

/// A map with one of everything.
fn full() -> Map {
    let p = |x: f64, y: f64| Point { at: [x, y], height: None, time: None };
    let timed = |x, h, t| Point { height: Some(h), time: Some(t), ..p(x, 46.5) };
    let item = |name: &str, kind, parts| Item { id: new_id(), name: name.into(), note: "a < b & \"c\"\nü".into(), color: Some("#12ab9f".into()), kind, parts };
    let ring = |a: f64, b: f64| vec![p(a, a), p(b, a), p(b, b), p(a, a)];
    Map {
        name: "Alles & mehr".into(),
        items: vec![
            item("Spot", Kind::Place, vec![vec![Point { height: Some(12.5), time: Some(1_783_188_202_500), ..p(-121.123456789, 46.1) }]]),
            item("Walk", Kind::Track, vec![vec![timed(7.0, 400.0, 0), timed(7.1, 500.25, 60_000)]]),
            item("Two walks", Kind::Track, vec![vec![timed(7.0, 400.0, 0), timed(7.1, 500.0, 60_000)], vec![timed(7.2, 1.0, 90_000), timed(7.3, 2.0, 99_000)]]),
            item("Plan", Kind::Route, vec![vec![p(1.0, 2.0), p(3.0, 4.0)], vec![p(5.0, 6.0), p(7.0, 8.0)]]),
            item("Lake", Kind::Area, vec![ring(0.0, 9.0), ring(5.0, 6.0)]),
        ],
    }
}

#[test]
fn times_are_read_and_written() {
    assert_eq!(time::parse("1970-01-01T00:00:00Z"), Some(0));
    assert_eq!(time::parse("2026-07-04T18:03:22.5Z"), time::parse("2026-07-04T20:03:22.500+02:00"));
    assert_eq!(time::parse("2026-07-04T18:03:22Z"), time::parse("2026-07-04 11:03:22-0700"));
    assert_eq!(time::parse("2026-07-04"), time::parse("2026-07-04T00:00Z"));
    for t in ["2000-02-29T23:59:59Z", "1999-12-31T00:00:00Z", "2024-02-29T12:00:00.007Z", "1969-12-31T23:59:59Z", "2100-03-01T00:00:00Z"] {
        assert_eq!(time::text(time::parse(t).unwrap()), t);
    }
    // One second apart in Unix time, as `date` has them.
    assert_eq!(time::parse("2026-07-04T18:03:22Z"), Some(1_783_188_202_000));
    for bad in ["", "yesterday", "2026-13-01T00:00:00Z", "2026-07-04T25:00:00Z", "2026-07", "2026-07-04T18", "é-é-é"] {
        assert_eq!(time::parse(bad), None, "{bad}");
    }
}

#[test]
fn every_format_gives_back_what_it_took() {
    let map = full();
    for format in [Format::Map, Format::Geojson, Format::Kml, Format::Gpx] {
        let mut back = read_bytes("x", format.write(&map).as_bytes()).unwrap();
        for (got, had) in back.items.iter_mut().zip(&map.items) {
            got.id = had.id.clone();
            if format == Format::Gpx {
                assert_eq!(got.color, None);
                got.color = had.color.clone();
            }
        }
        assert_eq!(back, map, "{format:?}");
    }
}

#[test]
fn gpx_of_others() {
    let map = read_bytes("x.gpx", GPX.as_bytes()).unwrap();
    assert_eq!(map.name, "Skyline & back");
    assert_eq!(names(&map), [("Panorama Point", Kind::Place), ("Plan", Kind::Route), ("Skyline & back", Kind::Track)]);
    assert_eq!((&*map.items[0].note, map.items[2].parts.len()), ("windy", 2), "the part with one point is gone");
    let about = map.items[2].about();
    // 2 and 1 hundredths of a degree of latitude; 97 and 30 up, and 3 that don't count.
    assert!((about.length_m - 3.0 * 1111.7).abs() < 3.0, "{}", about.length_m);
    assert_eq!((about.climb_m, about.time_s), (Some(130.0), Some(41 * 60)));
    assert_eq!(about.corners, [[-121.74, 46.78], [-121.74, 46.81]]);
    assert_eq!(map.items[0].about().height_m, Some(2059.0));

    let bytes: Vec<u8> = [0xff, 0xfe].into_iter().chain(GPX.encode_utf16().flat_map(u16::to_le_bytes)).collect();
    assert_eq!(names(&read_bytes("x", &bytes).unwrap()), names(&map));
    assert_eq!(read_bytes("x", b"<gpx><wpt lat='1' lon='2'><name>Caf\xe9</name></wpt></gpx>").unwrap().items[0].name, "Café");
}

#[test]
fn kml_of_others() {
    let map = read_bytes("x", KML.as_bytes()).unwrap();
    assert_eq!(names(&map), [("Ridge", Kind::Route), ("Lake", Kind::Area), ("Tour", Kind::Track)]);
    let ridge = &map.items[0];
    assert_eq!((ridge.color.as_deref(), &*ridge.note, ridge.parts[0][0].height), (Some("#ff8000"), "<b>steep</b>", None));
    assert_eq!((map.items[1].parts.len(), map.items[2].about().time_s), (2, Some(3600)));

    let file = temp("kmz").join("t.kmz");
    let mut zip = zip::ZipWriter::new(fs::File::create(&file).unwrap());
    for (name, text) in [("files/a.png", "x"), ("doc.kml", KML)] {
        zip.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
        std::io::Write::write_all(&mut zip, text.as_bytes()).unwrap();
    }
    zip.finish().unwrap();
    assert_eq!(names(&read(&file, "t.kmz").unwrap()), names(&map));
}

#[test]
fn geojson_of_others() {
    let text = r##"{"type":"FeatureCollection","features":[
      {"type":"Feature","properties":{"title":"A","marker-color":"#F00"},"geometry":{"type":"Point","coordinates":[1,2]}},
      {"type":"Feature","properties":null,"geometry":{"type":"MultiPolygon","coordinates":[[[[0,0],[1,0],[1,1]]],[[[5,5],[6,5],[6,6],[5,5]]]]}},
      {"type":"Feature","properties":{},"geometry":null},
      {"type":"Feature","id":7,"properties":{"name":"far"},"geometry":{"type":"LineString","coordinates":[[500000,4649776],[500100,4649776]]}},
      {"type":"Feature","properties":{"name":7},"geometry":{"type":"GeometryCollection","geometries":[{"type":"Point","coordinates":[3,4]},{"type":"Point","coordinates":["x"]}]}}]}"##;
    let map = read_bytes("my.trip.geojson", text.as_bytes()).unwrap();
    assert_eq!(names(&map), [("A", Kind::Place), ("my.trip", Kind::Area), ("my.trip 2", Kind::Area), ("my.trip 3", Kind::Place)]);
    assert_eq!((map.items[0].color.as_deref(), map.items[1].parts[0].len()), (Some("#ff0000"), 4), "the ring is closed");
    assert_eq!(names(&read_bytes("p", br#"{"type":"Point","coordinates":[1,2,3]}"#).unwrap()), [("p", Kind::Place)]);
}

#[test]
fn what_cannot_be_read_says_so() {
    for bad in [&b""[..], b"hello", b"<html/>", b"<gpx><trk>", b"{\"a\":1}", b"[1]", b"PK\x03\x04", b"\xff\xfe\x00", br#"{"type":"FeatureCollection","oroplot":2,"features":[]}"#] {
        assert!(read_bytes("x", bad).is_err(), "{}", String::from_utf8_lossy(bad));
    }
    assert_eq!(read_bytes("x", b"<gpx/>").unwrap().items, []);
}

#[test]
fn file_names_are_safe() {
    let all = [Format::Map.file_name("Rainier trip"), Format::Gpx.file_name("../a/b: c?"), Format::Kml.file_name(" . ")];
    assert_eq!(all, ["Rainier trip.oroplotmap", "-a-b- c-.gpx", "map.kml"]);
}

#[test]
fn maps_are_kept() {
    let dir = temp("store");
    let maps = Maps::open(&dir).unwrap();
    assert_eq!(maps.shelf(), Shelf::default());
    maps.begin("My map").unwrap();
    maps.begin("My map").unwrap();
    let mine = maps.shelf().shown.unwrap().id;
    let all = maps.create(full()).unwrap();
    maps.show(&all).unwrap();

    let maps = Maps::open(&dir).unwrap();
    maps.begin("My map").unwrap();
    let s = maps.shelf();
    assert_eq!(s.maps.iter().map(|m| (&*m.name, m.lines, m.places)).collect::<Vec<_>>(), [("Alles & mehr", 3, 2), ("My map", 0, 0)]);
    assert_eq!((&s.shown.unwrap().id, s.items.len()), (&all, 5));
    assert_eq!(geojson::read(&fs::read_to_string(&s.file).unwrap()).unwrap().items.len(), 5);

    let (spot, walk) = (s.items[0].id.clone(), s.items[1].id.clone());
    maps.hand_over(&all, &spot, &mine, true).unwrap();
    maps.hand_over(&all, &walk, &mine, false).unwrap();
    maps.rename_item(&mine, &walk, "Hike").unwrap();
    assert!(maps.hand_over(&all, &spot, "nowhere", false).is_err());
    assert!(maps.shelf().stamp > s.stamp);
    let (a, b) = (maps.copy(&all, None).unwrap(), maps.copy(&mine, None).unwrap());
    assert_eq!((a.items.len(), names(&b)), (4, vec![("Spot", Kind::Place), ("Hike", Kind::Track)]));
    assert_ne!(b.items[0].id, spot, "a copy is another thing");

    let file = maps.export(&mine, Some(&walk), Format::Gpx).unwrap();
    assert!(file.ends_with("Hike.gpx"));
    assert_eq!(names(&read(&file, "").unwrap()), [("Hike", Kind::Track)]);

    fs::write(dir.join(format!("{mine}.json")), "damaged").unwrap();
    maps.delete(&all).unwrap();
    let maps = Maps::open(&dir).unwrap();
    assert!(maps.shelf().maps.is_empty() && dir.join(format!("{mine}.json")).exists());
    maps.begin("My map").unwrap();
    maps.delete(&maps.shelf().shown.unwrap().id).unwrap();
    assert_eq!(maps.shelf().maps.len(), 1, "never without a map");
}
