//! Choosing, saving, pausing and deleting an area through the screens, as the apps do.
mod common;
use app_core::areas::*;
use app_core::screens::*;
use common::*;
use serde_json::{json, Value};
use std::path::Path;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;

/// Sends an event and does the slow work it asks for. Returns the last view and all effects.
fn send(screen: &mut dyn Screen, event: Value) -> (Value, Vec<Value>) {
    let mut step = screen.handle(&event);
    let mut effects = step.effects;
    while let Some(work) = step.work {
        step = screen.handle(&work());
        effects.append(&mut step.effects);
    }
    (step.view, effects)
}

fn phone(network: Network) -> Phone {
    Phone { network, free: 1 << 40, today: "2027-01-01".into() }
}

fn open(dir: &Path) -> (Arc<Net>, Arc<Areas>) {
    let net = Arc::new(Net::files());
    let areas = Arc::new(Areas::open(dir, CATALOG, net.clone()).unwrap());
    areas.set_phone(phone(Network::Wifi));
    (net, areas)
}

fn save() -> Value {
    json!({"name": "save", "called": "Area", "random": 5, "places": [
        {"name": "Far", "at": [20.0, 0.0]}, {"name": "Edge", "at": [0.15, 0.1]}, {"name": "Middle", "at": [0.02, 0.01]}]})
}

#[test]
fn a_rectangle_is_resized_and_saved() {
    let (net, areas) = open(&temp("rect"));
    let mut area = AreaScreen::new(areas.clone(), None);
    let first = area.handle(&json!({"name": "begin", "at": [0.0, 0.0]}));
    assert_eq!((&first.view["primary"]["key"], &first.view["parts"]), (&json!("sizing"), &json!([])));
    let late = first.work.unwrap()();
    let (view, _) = send(&mut area, json!({"name": "grip", "i": 4, "at": [0.9, 0.8]}));
    let bytes = &view["primary"]["bytes"];
    assert_eq!((&view["primary"]["key"], &view["map"]["corners"][2]), (&json!("save"), &json!([0.9, 0.8])));
    assert_eq!(area.handle(&late).view["primary"]["bytes"], *bytes, "an old answer changes nothing");
    let (moved, _) = send(&mut area, json!({"name": "moved", "at": [0.0, 0.0], "moving": true}));
    assert_eq!(moved["map"]["centre"], json!([0.0, 0.0]));

    let (view, _) = send(&mut area, json!({"name": "include", "id": "terrain"}));
    assert_eq!((&view["with"], &view["notice"]["key"]), (&json!("map"), &json!("no_terrain")));
    let (view, _) = send(&mut area, json!({"name": "include", "id": "map"}));
    assert_eq!(view["primary"]["enabled"], false);
    send(&mut area, json!({"name": "include", "id": "map"}));
    let (_, effects) = send(&mut area, save());
    assert_eq!(effects, [json!({"do": "fetch"}), json!({"do": "leave", "to": "settings"})]);
    assert_eq!(net.deliver(&areas, usize::MAX).last(), Some(&true));
    let saved = &areas.list()[0];
    assert_eq!((&*saved.name, &*saved.saved, saved.layers.len()), ("Middle", "2027-01-01", 1));

    let mut again = AreaScreen::new(areas.clone(), Some(&saved.id));
    let (view, _) = send(&mut again, json!({"name": "begin", "at": [9.0, 9.0]}));
    assert_eq!((&view["with"], &view["map"]["corners"]), (&json!("map"), &json!(saved.shape.corners)));
    send(&mut again, save());
    assert_eq!((areas.loading()[0].area.id.as_str(), areas.loading().len()), (saved.id.as_str(), 1), "in place of the old one");
}

#[test]
fn a_shape_is_drawn_and_undone() {
    let (_, areas) = open(&temp("drawn"));
    let mut area = AreaScreen::new(areas, None);
    send(&mut area, json!({"name": "begin", "at": [0.0, 0.0]}));
    let (view, _) = send(&mut area, json!({"name": "shape", "id": "draw"}));
    assert_eq!((&view["primary"]["key"], &view["can_undo"]), (&json!("finish"), &json!(false)));
    for at in [[-0.3, -0.3], [0.3, -0.3]] {
        send(&mut area, json!({"name": "point", "at": at}));
    }
    let (view, _) = send(&mut area, json!({"name": "point", "at": [-0.3, -0.3], "grip": 0}));
    assert_eq!(view["map"]["open"], true, "two corners are no area");
    send(&mut area, json!({"name": "point", "at": [0.0, 0.3]}));
    let (view, _) = send(&mut area, json!({"name": "point", "at": [-0.3, -0.3], "grip": 0}));
    assert_eq!((&view["map"]["open"], &view["primary"]["key"]), (&json!(false), &json!("save")));
    let closed = view["map"]["corners"].clone();
    for (x, moving) in [(0.1, true), (0.2, true), (0.25, false)] {
        send(&mut area, json!({"name": "grip", "i": 2, "at": [x, 0.3], "moving": moving}));
    }
    let (view, _) = send(&mut area, json!({"name": "undo"}));
    assert_eq!(view["map"]["corners"], closed, "a drag is one step");
    let (view, _) = send(&mut area, json!({"name": "undo"}));
    assert_eq!(view["map"]["open"], true);
}

#[test]
fn without_signal_the_screen_asks_again_later() {
    let (net, areas) = open(&temp("signal"));
    let mut area = AreaScreen::new(areas.clone(), None);
    areas.set_phone(phone(Network::None));
    net.down.store(true, Relaxed);
    let (view, _) = send(&mut area, json!({"name": "begin", "at": [0.0, 0.0]}));
    assert_eq!((&view["notice"]["key"], &view["primary"]["enabled"]), (&json!("offline"), &json!(false)));
    net.down.store(false, Relaxed);
    areas.set_phone(phone(Network::Mobile));
    let (view, _) = send(&mut area, json!({"name": "look"}));
    assert_eq!((&view["notice"]["key"], &view["primary"]["key"]), (&json!("mobile"), &json!("later")));
}

#[test]
fn a_download_is_paused_stopped_and_renewed() {
    let dir = temp("course");
    let (net, areas) = open(&dir);
    let mut area = AreaScreen::new(areas.clone(), None);
    send(&mut area, json!({"name": "begin", "at": [0.0, 0.0]}));
    send(&mut area, save());
    let id = areas.loading()[0].area.id.clone();
    let mut settings = Settings::new(areas.clone());
    let state = |view: &Value| view["areas"][0]["state"].as_str().unwrap().to_string();
    let press = json!({"name": "area", "id": id});

    areas.set_phone(phone(Network::Mobile));
    assert_eq!(state(&send(&mut settings, json!({"name": "look"})).0), "wifi");
    let before = areas.due();
    assert!(before.iter().all(|d| !d.mobile), "waits for Wi-Fi by itself");
    assert_eq!(state(&send(&mut settings, press.clone()).0), "loading");
    assert!(areas.due().iter().zip(&before).all(|(now, old)| now.mobile && now.key != old.key));
    assert_eq!(state(&send(&mut settings, press.clone()).0), "held");
    assert!(areas.due().is_empty());
    assert_eq!(open(&dir).1.loading()[0].mode, Mode::Held, "also after a restart");
    send(&mut settings, press.clone());

    // The server fails, and then has a new version.
    let due = areas.due();
    (0..8).for_each(|_| assert!(!areas.take(&due[0].key, 503, None, Path::new("nowhere"))));
    assert_eq!((state(&send(&mut settings, json!({"name": "look"})).0), areas.due().len()), ("stopped".into(), 0));
    send(&mut settings, press.clone());
    *net.version.lock().unwrap() = "v2";
    net.deliver(&areas, 1);
    assert_eq!(areas.loading()[0].stop, Some(Stop::Changed));
    areas.set_phone(phone(Network::Wifi));
    send(&mut settings, press.clone());
    let due = areas.due();
    assert!(!due.is_empty() && due.iter().all(|d| d.range.etag.as_deref() == Some("v2")), "{:?}", areas.loading());
    assert!(!areas.take(&before[0].key, 206, Some("v1"), Path::new("nowhere")), "an answer to the old plan doesn't count");
    assert_eq!(areas.loading()[0].stop, None);

    net.deliver(&areas, usize::MAX);
    assert_eq!(state(&send(&mut settings, json!({"name": "look"})).0), "ready");
    send(&mut settings, json!({"name": "renamed", "id": id, "to": " Home "}));
    let (view, _) = send(&mut settings, json!({"name": "open", "id": id}));
    assert_eq!((&view["sheet"], &view["area"]["name"]), (&json!("area"), &json!("Home")));
    send(&mut settings, json!({"name": "delete"}));
    let (view, effects) = send(&mut settings, json!({"name": "sure"}));
    assert_eq!((&view["areas"], &view["sheet"], effects.len()), (&Value::Null, &Value::Null, 2));
}

#[test]
fn a_full_phone_fetches_nothing() {
    let (_, areas) = open(&temp("full"));
    let mut area = AreaScreen::new(areas.clone(), None);
    send(&mut area, json!({"name": "begin", "at": [0.0, 0.0]}));
    send(&mut area, save());
    areas.set_phone(Phone { free: 100, ..phone(Network::Wifi) });
    let (view, _) = send(&mut Settings::new(areas.clone()), json!({"name": "look"}));
    assert_eq!((&view["areas"][0]["state"], &view["notice"]["key"]), (&json!("failed"), &json!("full")));
    assert!(areas.due().is_empty());
}

#[test]
fn the_map_follows_until_it_is_pulled_away() {
    let (_, areas) = open(&temp("follow"));
    let mut map = MapScreen::new(areas.clone());
    let see = |view: &Value| (view["map"]["follow"].clone(), view["notice"]["key"].clone());
    let keep = |follow: bool, layers: Value| json!({"do": "keep", "screen": "map", "state": {"follow": follow, "layers": layers}});
    send(&mut map, json!({"name": "begin", "kept": null}));
    let (view, effects) = send(&mut map, json!({"name": "locate"}));
    assert_eq!((see(&view), effects), ((json!(false), Value::Null), vec![json!({"do": "ask_position"}), keep(true, json!({}))]));

    let (view, _) = send(&mut map, json!({"name": "gps", "allowed": false}));
    assert_eq!(see(&view), (json!(false), json!("gps_off")));
    assert_eq!(send(&mut map, json!({"name": "notice"})).1, [json!({"do": "phone_settings"})]);
    let (view, _) = send(&mut map, json!({"name": "moved", "at": [0.0, 0.0], "zoom": 9.0, "by_user": true}));
    assert_eq!(see(&view), (json!(false), Value::Null), "who goes on without a position isn't told again");

    send(&mut map, json!({"name": "gps", "allowed": true}));
    send(&mut map, json!({"name": "locate"}));
    let (view, _) = send(&mut map, json!({"name": "position", "at": [0.0, 0.0], "error_m": 300.0}));
    assert_eq!(see(&view), (json!(true), json!("gps_rough")));
    let (view, _) = send(&mut map, json!({"name": "moved", "at": [0.0, 0.0], "zoom": 13.0, "by_user": true}));
    assert_eq!(view["map"]["follow"], true, "only the zoom changed");
    let (view, effects) = send(&mut map, json!({"name": "let_go"}));
    assert_eq!((see(&view), effects), ((json!(false), json!("unsaved")), vec![keep(false, json!({}))]));

    let (view, effects) = send(&mut map, json!({"name": "layer", "id": "slope"}));
    assert_eq!((&view["map"]["slope"], &effects), (&json!(true), &vec![keep(false, json!({"slope": true}))]));
    let (view, _) = send(&mut MapScreen::new(areas), json!({"name": "begin", "kept": effects[0]["state"]}));
    assert_eq!((&view["map"]["slope"], &view["map"]["contours"]), (&json!(true), &json!(true)), "after a restart");
}

#[test]
fn the_map_says_where_it_is_not_saved() {
    let (net, areas) = open(&temp("unsaved"));
    let mut map = MapScreen::new(areas.clone());
    let mut look = |network, at: [f64; 2]| {
        areas.set_phone(phone(network));
        let (view, _) = send(&mut map, json!({"name": "moved", "at": at, "zoom": 12.0}));
        (view["notice"]["key"].clone(), view["map"]["edge"].as_array().map_or(0, Vec::len), send(&mut map, json!({"name": "notice"})).1)
    };
    let (here, away) = ([0.0, 0.0], [5.0, 5.0]);
    assert_eq!(look(Network::Wifi, here), (json!("unsaved"), 0, vec![json!({"do": "open", "screen": "area"})]));
    assert_eq!(look(Network::None, here), (json!("none_saved"), 0, vec![]));

    areas.set_phone(phone(Network::Wifi));
    let mut area = AreaScreen::new(areas.clone(), None);
    send(&mut area, json!({"name": "begin", "at": here}));
    send(&mut area, save());
    assert_eq!(look(Network::Wifi, here).0, Value::Null, "it is on its way");
    assert_eq!(look(Network::None, here).0, json!("none_saved"), "but not here yet");
    areas.set_phone(phone(Network::Wifi));
    net.deliver(&areas, usize::MAX);
    assert_eq!(look(Network::None, here), (Value::Null, 1, vec![]));
    assert_eq!(look(Network::None, away), (json!("edge"), 1, vec![json!({"do": "leave", "to": "settings"})]));
    assert_eq!(look(Network::Wifi, away).0, json!("unsaved"));
}
