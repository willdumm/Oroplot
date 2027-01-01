//! GPX 1.0 and 1.1. Every line is written as a track, which more programs take than a route. An area is its outline, named
//! by the track's type. Colors have no common place in GPX, and are left out.

use super::xml::{is, kid, kids, tag, text};
use super::{time, Item, Kind, Map, Point, Shapes};
use crate::Res;
use roxmltree::Node;

const AREA: &str = "area";

fn point(n: Node) -> Option<Point> {
    let number = |k| n.attribute(k)?.trim().parse().ok();
    Some(Point { at: [number("lon")?, number("lat")?], height: text(n, "ele").parse().ok(), time: time::parse(text(n, "time")) })
}

pub fn read(gpx: Node) -> Res<Map> {
    let mut items = Vec::new();
    for n in gpx.children().filter(Node::is_element) {
        let points = |of: Node, name| kids(of, name).filter_map(point).collect::<Vec<_>>();
        let note = ["desc", "cmt"].map(|k| text(n, k)).into_iter().find(|t| !t.is_empty()).unwrap_or("");
        let like = Item { name: text(n, "name").into(), note: note.into(), ..Item::default() };
        let mut shapes = Shapes::default();
        if is(n, "wpt") {
            shapes.points.extend(point(n));
        } else if is(n, "rte") {
            shapes.lines.push(points(n, "rtept"));
        } else if is(n, "trk") {
            let parts = kids(n, "trkseg").map(|s| points(s, "trkpt")).collect();
            if text(n, "type") == AREA {
                shapes.areas.push(parts);
            } else {
                shapes.lines = parts;
            }
        }
        items.extend(shapes.items(&like));
    }
    // 1.0 has the name outside.
    Ok(Map { name: text(kid(gpx, "metadata").unwrap_or(gpx), "name").into(), items })
}

pub fn write(map: &Map) -> String {
    let point = |name: &str, p: &Point, more: &str| {
        let height = p.height.map_or(String::new(), |h| tag("ele", &h.to_string()));
        let time = p.time.map_or(String::new(), |t| tag("time", &time::text(t)));
        format!("<{name} lat=\"{}\" lon=\"{}\">{height}{time}{more}</{name}>\n", p.at[1], p.at[0])
    };
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"Oroplot\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n");
    out += &format!("<metadata>{}</metadata>\n", tag("name", &map.name));
    let about = |i: &Item| tag("name", &i.name) + &tag("desc", &i.note);
    // The places come first in GPX.
    for i in map.items.iter().filter(|i| i.kind == Kind::Place) {
        out += &point("wpt", &i.parts[0][0], &about(i));
    }
    for i in map.items.iter().filter(|i| i.kind != Kind::Place) {
        out += &format!("<trk>{}{}\n", about(i), tag("type", if i.kind == Kind::Area { AREA } else { "" }));
        for part in &i.parts {
            out += "<trkseg>\n";
            part.iter().for_each(|p| out += &point("trkpt", p, ""));
            out += "</trkseg>\n";
        }
        out += "</trk>\n";
    }
    out + "</gpx>\n"
}
