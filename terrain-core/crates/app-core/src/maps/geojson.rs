//! GeoJSON, which is also how a map is kept and how it goes to another phone (`app/docs/map-format.md`).

use super::{color, time, Item, Kind, Map, Point, Shapes};
use crate::Res;
use serde_json::{json, Map as Object, Value};

/// Of our additions. A file with a higher one may mean something else by them.
const VERSION: u64 = 1;

fn point(at: &Value, when: &Value) -> Option<Point> {
    let n = |i: usize| at.get(i)?.as_f64();
    Some(Point { at: [n(0)?, n(1)?], height: n(2), time: when.as_str().and_then(time::parse) })
}

fn list(v: &Value) -> &[Value] {
    v.as_array().map_or(&[], Vec::as_slice)
}

fn points(at: &Value, times: &Value) -> Vec<Point> {
    list(at).iter().enumerate().filter_map(|(i, p)| point(p, &times[i])).collect()
}

fn shapes(g: &Value, times: &Value, out: &mut Shapes) {
    let (at, none) = (&g["coordinates"], &Value::Null);
    let area = |rings: &Value| list(rings).iter().map(|r| points(r, none)).collect();
    match g["type"].as_str().unwrap_or("") {
        "Point" => out.points.extend(point(at, times)),
        "MultiPoint" => out.points.extend(points(at, none)),
        "LineString" => out.lines.push(points(at, times)),
        "MultiLineString" => out.lines.extend(list(at).iter().enumerate().map(|(i, l)| points(l, &times[i]))),
        "Polygon" => out.areas.push(area(at)),
        "MultiPolygon" => out.areas.extend(list(at).iter().map(area)),
        "GeometryCollection" => list(&g["geometries"]).iter().for_each(|g| shapes(g, none, out)),
        _ => {}
    }
}

fn feature(f: &Value) -> Vec<Item> {
    let p = &f["properties"];
    let text = |keys: &[&str]| keys.iter().find_map(|k| p[*k].as_str()).unwrap_or("").trim().to_string();
    let like = Item {
        id: f["id"].as_str().unwrap_or("").into(),
        name: text(&["name", "title", "Name"]),
        note: text(&["description", "desc", "note"]),
        color: ["stroke", "marker-color", "color", "fill"].iter().find_map(|k| color(p[*k].as_str()?)),
        ..Item::default()
    };
    let times = [&p["coordTimes"], &p["coordinateProperties"]["times"], &p["time"]].into_iter().find(|t| !t.is_null()).unwrap_or(&Value::Null);
    let mut found = Shapes::default();
    shapes(&f["geometry"], times, &mut found);
    found.items(&like)
}

pub fn read(text: &str) -> Res<Map> {
    let v: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if v["oroplot"].as_u64().is_some_and(|n| n > VERSION) {
        return Err("this map was made by a newer Oroplot".into());
    }
    let items = match v["type"].as_str() {
        Some("FeatureCollection") => list(&v["features"]).iter().flat_map(feature).collect(),
        Some("Feature") => feature(&v),
        // A shape alone.
        Some(_) => feature(&json!({"geometry": v})),
        None => return Err("this isn't GeoJSON".into()),
    };
    Ok(Map { name: v["name"].as_str().unwrap_or("").trim().into(), items })
}

/// One part stands alone, several in a list.
fn one_or_all(mut parts: Vec<Value>) -> Value {
    if parts.len() == 1 { parts.remove(0) } else { parts.into() }
}

pub fn write(map: &Map) -> String {
    let features = map.items.iter().map(|i| {
        let at = |p: &Point| p.height.map_or(json!(p.at), |h| json!([p.at[0], p.at[1], h]));
        let parts: Vec<Value> = i.parts.iter().map(|part| part.iter().map(at).collect()).collect();
        let (shape, coordinates) = match i.kind {
            Kind::Place => ("Point", parts[0][0].clone()),
            Kind::Area => ("Polygon", parts.into()),
            _ if parts.len() == 1 => ("LineString", one_or_all(parts)),
            _ => ("MultiLineString", one_or_all(parts)),
        };
        let mut p = Object::new();
        p.insert("name".into(), json!(i.name));
        p.insert("kind".into(), json!(i.kind));
        if !i.note.is_empty() {
            p.insert("description".into(), json!(i.note));
        }
        if let Some(c) = &i.color {
            let keys: &[&str] = match i.kind {
                Kind::Place => &["marker-color"],
                Kind::Area => &["stroke", "fill"],
                _ => &["stroke"],
            };
            keys.iter().for_each(|k| drop(p.insert((*k).into(), json!(c))));
        }
        if i.parts.iter().flatten().any(|p| p.time.is_some()) {
            let when = |p: &Point| json!(p.time.map(time::text));
            let times: Vec<Value> = i.parts.iter().map(|part| part.iter().map(when).collect()).collect();
            match i.kind {
                Kind::Place => p.insert("time".into(), times[0][0].clone()),
                _ => p.insert("coordTimes".into(), one_or_all(times)),
            };
        }
        json!({"type": "Feature", "id": i.id, "properties": p, "geometry": {"type": shape, "coordinates": coordinates}})
    });
    json!({"type": "FeatureCollection", "oroplot": VERSION, "name": map.name, "features": features.collect::<Vec<_>>()}).to_string()
}
