//! KML, with Google's tracks for times.

use super::xml::{is, kid, kids, tag, text};
use super::{color, time, Item, Kind, Map, Point, Shapes};
use crate::Res;
use roxmltree::Node;
use std::collections::HashMap;

/// `lon,lat,height` or, in a track, `lon lat height`.
fn point(words: &str, between: impl Fn(char) -> bool) -> Option<Point> {
    let mut n = words.split(between).filter(|w| !w.is_empty()).map(|w| w.parse::<f64>().ok());
    Some(Point { at: [n.next()??, n.next()??], height: n.next().flatten(), time: None })
}

/// Height 0 everywhere means that the file has none.
fn heights(mut points: Vec<Point>) -> Vec<Point> {
    if points.iter().all(|p| p.height == Some(0.0)) {
        points.iter_mut().for_each(|p| p.height = None);
    }
    points
}

fn coordinates(n: Node) -> Vec<Point> {
    heights(text(n, "coordinates").split_whitespace().filter_map(|w| point(w, |c| c == ',')).collect())
}

fn shapes(n: Node, out: &mut Shapes) {
    for g in n.children().filter(Node::is_element) {
        match g.tag_name().name() {
            "Point" => out.points.extend(coordinates(g)),
            "LineString" | "LinearRing" => out.lines.push(coordinates(g)),
            "Polygon" => {
                let sides = ["outerBoundaryIs", "innerBoundaryIs"].into_iter().flat_map(|side| kids(g, side));
                out.areas.push(sides.flat_map(|b| kids(b, "LinearRing")).map(coordinates).collect());
            }
            "Track" => {
                let times = kids(g, "when").map(|w| time::parse(w.text().unwrap_or("")));
                let points = kids(g, "coord").filter_map(|c| point(c.text().unwrap_or(""), char::is_whitespace));
                let times = times.chain(std::iter::repeat(None));
                out.lines.push(heights(points.zip(times).map(|(p, time)| Point { time, ..p }).collect()));
            }
            "MultiGeometry" | "MultiTrack" => shapes(g, out),
            _ => {}
        }
    }
}

struct Styles<'a, 'b>(HashMap<&'a str, Node<'a, 'b>>);

impl<'a, 'b: 'a> Styles<'a, 'b> {
    /// The color of `part` in the style that stands in `n` or that `n` names.
    fn color(&self, n: Node<'a, 'b>, part: &'static str, depth: u8) -> Option<String> {
        if depth > 4 {
            return None;
        }
        let own = kid(n, "Style").and_then(|s| self.from(s, part, depth));
        own.or_else(|| self.from(*self.0.get(text(n, "styleUrl").split('#').nth(1)?)?, part, depth))
    }

    fn from(&self, style: Node<'a, 'b>, part: &'static str, depth: u8) -> Option<String> {
        if is(style, "StyleMap") {
            return self.color(kids(style, "Pair").find(|p| text(*p, "key") == "normal")?, part, depth + 1);
        }
        // Opacity, blue, green, red.
        let c = text(kid(style, part)?, "color").trim_start_matches('#');
        let (b, g, r) = (c.get(2..4)?, c.get(4..6)?, c.get(6..8)?);
        color(&format!("#{r}{g}{b}"))
    }
}

pub fn read(kml: Node) -> Res<Map> {
    let styles = kml.descendants().filter(|n| is(*n, "Style") || is(*n, "StyleMap"));
    let styles = Styles(styles.filter_map(|n| Some((n.attribute("id")?, n))).collect());
    let mut items = Vec::new();
    for n in kml.descendants().filter(|n| is(*n, "Placemark")) {
        let mut found = Shapes::default();
        shapes(n, &mut found);
        if let (Some(t), [p]) = (kid(n, "TimeStamp"), &mut found.points[..]) {
            p.time = time::parse(text(t, "when"));
        }
        let like = Item { name: text(n, "name").into(), note: text(n, "description").into(), ..Item::default() };
        items.extend(found.items(&like).into_iter().map(|i| {
            let color = match i.kind {
                // White leaves an icon as it is.
                Kind::Place => styles.color(n, "IconStyle", 0).filter(|c| c != "#ffffff"),
                _ => styles.color(n, "LineStyle", 0),
            };
            Item { color, ..i }
        }));
    }
    let outer = ["Document", "Folder"].into_iter().find_map(|k| kid(kml, k)).unwrap_or(kml);
    Ok(Map { name: text(outer, "name").into(), items })
}

fn coordinate(p: &Point, between: char) -> String {
    let height = p.height.map_or(String::new(), |h| format!("{between}{h}"));
    format!("{}{between}{}{height}", p.at[0], p.at[1])
}

fn geometry(i: &Item) -> String {
    let list = |part: &Vec<Point>| tag("coordinates", &part.iter().map(|p| coordinate(p, ',')).collect::<Vec<_>>().join(" "));
    let many = |name: &str, all: Vec<String>| if all.len() == 1 { all.concat() } else { format!("<{name}>{}</{name}>", all.concat()) };
    match i.kind {
        Kind::Place => format!("<Point>{}</Point>", list(&i.parts[0])),
        Kind::Area => {
            let ring = |(n, part)| {
                let side = if n == 0 { "outerBoundaryIs" } else { "innerBoundaryIs" };
                format!("<{side}><LinearRing>{}</LinearRing></{side}>", list(part))
            };
            format!("<Polygon>{}</Polygon>", i.parts.iter().enumerate().map(ring).collect::<String>())
        }
        _ if i.parts.iter().flatten().all(|p| p.time.is_some()) => {
            let track = |part: &Vec<Point>| {
                let times: String = part.iter().filter_map(|p| p.time).map(|t| tag("when", &time::text(t))).collect();
                let points: String = part.iter().map(|p| tag("gx:coord", &coordinate(p, ' '))).collect();
                format!("<gx:Track>{times}{points}</gx:Track>")
            };
            many("gx:MultiTrack", i.parts.iter().map(track).collect())
        }
        _ => many("MultiGeometry", i.parts.iter().map(|part| format!("<LineString><tessellate>1</tessellate>{}</LineString>", list(part))).collect()),
    }
}

pub fn write(map: &Map) -> String {
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\" xmlns:gx=\"http://www.google.com/kml/ext/2.2\">\n<Document>");
    out += &(tag("name", &map.name) + "\n");
    for i in &map.items {
        let time = i.parts[0][0].time.filter(|_| i.kind == Kind::Place).map_or(String::new(), |t| tag("when", &time::text(t)));
        let style = i.color.as_ref().map_or(String::new(), |c| {
            let bgr = [&c[5..7], &c[3..5], &c[1..3]].concat();
            match i.kind {
                Kind::Place => format!("<Style><IconStyle><color>ff{bgr}</color></IconStyle></Style>"),
                Kind::Area => format!("<Style><LineStyle><color>ff{bgr}</color></LineStyle><PolyStyle><color>40{bgr}</color></PolyStyle></Style>"),
                _ => format!("<Style><LineStyle><color>ff{bgr}</color><width>4</width></LineStyle></Style>"),
            }
        });
        let when = if time.is_empty() { time } else { format!("<TimeStamp>{time}</TimeStamp>") };
        out += &format!("<Placemark>{}{}{when}{style}{}</Placemark>\n", tag("name", &i.name), tag("description", &i.note), geometry(i));
    }
    out + "</Document>\n</kml>\n"
}
