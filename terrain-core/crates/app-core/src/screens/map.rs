//! The map, and what belongs to the named map it shows. Layout: `app/ui/screens/map.json`.

use super::{layers, Screen, Step, Steps, Work};
use crate::areas::{Area, Areas, Loading, Network, Phone};
use crate::layers::{OwnLayer, OwnLayers};
use crate::maps::{distance, read, About, Fix, Format, Item, Kind, Map, Maps, Phase, Recorded, Recording, Shelf, P};
use crate::names::{self, Names, Spot};
use crate::Res;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::{Arc, Mutex};

/// The layers of the terrain, and whether they show at first.
const TERRAIN: [(&str, bool); 3] = [("contours", true), ("slope", false), ("shade", true)];
/// From this zoom on the user looks at a place, not for one, and is told that it isn't saved.
const CLOSE: f64 = 11.0;
/// The layers of the shown map, which show at first.
const MINE: [&str; 2] = ["tracks", "places"];
/// A position that may be wrong by more than this, in metres, is called rough.
const ROUGH: f64 = 100.0;
/// A place of the user this near, in metres, names the end of a track.
const AT: f64 = 200.0;
/// How many places the search remembers.
const RECENT: usize = 5;
/// The eight directions, keys of `bearing`.
const BEARINGS: [&str; 8] = ["north", "north_east", "east", "south_east", "south", "south_west", "west", "north_west"];

#[derive(Deserialize)]
#[serde(tag = "name", rename_all = "snake_case")]
enum Event {
    /// The start, with the last `state` of the effect `keep`, and the word for a first map.
    Begin {
        kept: Option<Kept>,
        #[serde(default)]
        called: String,
    },
    /// Whether the app may know the position; null if the user wasn't asked yet.
    Gps { allowed: Option<bool> },
    Position(Me),
    /// The map came to rest with `at` in the middle.
    Moved {
        at: P,
        zoom: f64,
        #[serde(default)]
        by_user: bool,
    },
    /// The user pulled the map away from the position.
    LetGo,
    Locate,
    Layers,
    Layer { id: String },
    Close,
    /// The button of the notice.
    Notice,
    /// The list of maps.
    Maps,
    /// What is in the shown map, and what can be done with it.
    More,
    New,
    /// A map of the list, or a thing of the shown map.
    Open { id: String },
    /// The user touched this thing of the shown map, or a name that the map has (`kind` is the map's word), or nothing.
    Tapped {
        id: Option<String>,
        called: Option<String>,
        #[serde(default)]
        kind: String,
        #[serde(default)]
        at: P,
    },
    /// The user held a finger on this point.
    Held { at: P },
    /// How high the place of the panel is.
    Height { at: P, metres: Option<f64> },
    /// Puts that place into the shown map.
    Save,
    /// Starts to draw a line, an area or a point.
    Draw,
    Tool { id: Tool },
    /// A touch on the map, unless on the point `grip`.
    Point { at: P, grip: Option<usize> },
    /// The point `i` is dragged.
    Grip {
        i: usize,
        at: P,
        #[serde(default)]
        moving: bool,
    },
    Undo,
    /// Puts the drawing into the shown map, under the name `called`.
    Done {
        #[serde(default)]
        called: String,
        #[serde(default)]
        between: String,
    },
    /// A better name for the thing that is still called `was`.
    Better { id: String, was: String, called: String },
    Search,
    /// The text to search for.
    Type { value: String },
    /// The search for this text is done.
    Found { text: String },
    /// The button when nothing was found.
    Areas,
    /// Without an `id` to choose a file, else what to do with it: `new` or `add`.
    Import { id: Option<String> },
    /// The file to import, from the user's choice or from another app.
    File { path: String, called: String },
    /// That file is read.
    Read,
    Share,
    Export { id: Format },
    /// The file to give away is written, if that worked.
    Exported { path: Option<String> },
    Given { went: bool },
    Rename,
    Renamed { id: String, to: String },
    Delete,
    /// The same for one thing.
    Discard,
    Sure,
    /// Without an `id` to choose the map, else into that one.
    Move { id: Option<String> },
    /// Whether the thing stays in the shown map too.
    Copy,
    /// Starts a track.
    Record,
    /// A position for it.
    Fix(Fix),
    Pause,
    Resume,
    /// With words for its name: `between` has `{s}` and `{d}` for the places at its ends, `called` is for when there are none.
    Finish {
        #[serde(default)]
        called: String,
        #[serde(default)]
        between: String,
    },
    /// The name that was found.
    Named { called: String },
    /// The user typed a name.
    Name { value: String },
    /// Puts the track into the shown map; `called` if it has no name.
    Keep {
        #[serde(default)]
        called: String,
    },
    #[serde(other)]
    Other,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct Me {
    at: P,
    error_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Gps {
    #[default]
    Unasked,
    Allowed,
    Denied,
}

/// What a restart doesn't change.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
struct Kept {
    /// The map should follow the position, which needs the permission too.
    follow: bool,
    /// Layers that the user switched.
    layers: BTreeMap<String, bool>,
    /// What was found last, the newest first.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    recent: Vec<Spot>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Sheet {
    #[default]
    None,
    Layers,
    Maps,
    Import,
    More,
    Share,
    Sure,
    Move,
    Search,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Tool {
    #[default]
    Line,
    Area,
    Point,
}

/// What the user draws on the map.
#[derive(Default, Deserialize)]
#[serde(default)]
struct Drawing {
    tool: Tool,
    steps: Steps<Vec<P>>,
}

impl Drawing {
    fn corners(&self) -> Vec<P> {
        self.steps.now()
    }

    /// As a thing for the map, if there is enough of it.
    fn item(&self) -> Option<Item> {
        let kind = match self.tool {
            Tool::Line => Kind::Route,
            Tool::Area => Kind::Area,
            Tool::Point => Kind::Place,
        };
        Item::drawn(kind, &self.corners())
    }
}

/// What the question before deleting is about.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Doomed {
    /// The thing of the panel, or else the shown map.
    #[default]
    Stored,
    Track,
    Drawing,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Search {
    text: String,
    /// `None` while the first search runs.
    found: Option<Vec<Spot>>,
}

/// A place that isn't in the shown map.
#[derive(Deserialize)]
struct Place {
    spot: Spot,
    height_m: Option<f64>,
}

/// The file that is being imported.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
struct Incoming {
    name: String,
    /// Key of `file_state`.
    state: String,
    tracks: usize,
    places: usize,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct State {
    kept: Kept,
    gps: Gps,
    me: Option<Me>,
    /// The middle of the map, once it is known.
    at: Option<P>,
    zoom: f64,
    sheet: Sheet,
    /// The thing of the shown map that the panel is about.
    item: Option<String>,
    /// Or this place.
    place: Option<Place>,
    search: Search,
    /// Leave a copy when it moves.
    copy: bool,
    file: Incoming,
    /// Something couldn't be written, which the user must know.
    unsaved: bool,
    track: Option<Recorded>,
    drawing: Option<Drawing>,
    doomed: Doomed,
    /// A finished track had no line.
    nothing: bool,
}

impl State {
    fn on(&self, layer: &str) -> bool {
        let first = TERRAIN.iter().all(|(id, on)| *id != layer || *on);
        self.kept.layers.get(layer).copied().unwrap_or(first)
    }

    fn recording(&self) -> bool {
        self.track.as_ref().is_some_and(|t| t.state == Phase::On)
    }

    /// The key of `map_notice` and `map_notice_do`, the tone, and whether it has a button.
    fn notice(&self, saved: &[Area], loading: &[Loading], phone: &Phone) -> Option<(&'static str, &'static str, bool)> {
        let inside = |area: &Area| self.at.is_none_or(|p| area.shape.holds(p));
        let outside = !saved.iter().any(inside);
        let (offline, follow) = (phone.network == Network::None, self.kept.follow || self.recording());
        match &self.me {
            _ if self.unsaved => Some(("not_kept", "warn", false)),
            _ if self.nothing => Some(("no_track", "plain", false)),
            _ if follow && self.gps == Gps::Denied => Some(("gps_off", "warn", true)),
            _ if offline && outside && saved.is_empty() => self.at.map(|_| ("none_saved", "warn", false)),
            _ if offline && outside => Some(("edge", "warn", true)),
            Some(me) if follow && me.error_m > ROUGH => Some(("gps_rough", "plain", false)),
            _ if !offline && outside && self.zoom >= CLOSE && !loading.iter().any(|l| inside(&l.area)) => Some(("unsaved", "plain", true)),
            _ => None,
        }
    }

    fn close(&mut self) {
        let map = self.item.is_none() && self.doomed == Doomed::Stored;
        self.sheet = match self.sheet {
            Sheet::None if self.item.is_none() && self.place.is_none() && self.drawing.is_some() => {
                // A few points are soon drawn again.
                let much = self.drawing.as_ref().is_some_and(|d| d.corners().len() > 2);
                if much {
                    self.doomed = Doomed::Drawing;
                    self.sheet = Sheet::Sure;
                } else {
                    self.drawing = None;
                }
                return;
            }
            Sheet::None => {
                (self.item, self.place) = (None, None);
                Sheet::None
            }
            Sheet::Import => Sheet::Maps,
            Sheet::Share | Sheet::Sure if map => Sheet::More,
            _ => Sheet::None,
        };
        self.doomed = Doomed::Stored;
    }

    /// Where the user is, as far as the app may know.
    fn user(&self) -> Option<P> {
        self.me.as_ref().filter(|_| self.gps == Gps::Allowed).map(|me| me.at)
    }

    /// The places that the search sheet lists.
    fn listed(&self) -> &[Spot] {
        if self.search.text.trim().is_empty() { &self.kept.recent } else { self.search.found.as_deref().unwrap_or_default() }
    }

    /// What the open sheet needs beyond the rest.
    fn sheet(&self, shelf: &Shelf, view: &mut Value) {
        let item = self.item.as_ref().and_then(|id| shelf.items.iter().find(|i| i.id == *id));
        let shown = shelf.shown.clone().unwrap_or_default();
        let list = |own: bool| {
            let all = shelf.maps.iter().filter(|m| own || m.id != shown.id);
            all.map(|m| json!({"id": m.id, "name": m.name, "tracks": m.lines, "places": m.places, "on": m.id == shown.id})).collect::<Vec<_>>()
        };
        match self.sheet {
            Sheet::None | Sheet::Layers => {}
            Sheet::Maps => view["maps"] = list(true).into(),
            Sheet::Move => (view["maps"], view["copy"]) = (list(false).into(), self.copy.into()),
            Sheet::Import => view["file"] = json!(self.file),
            Sheet::Search => {
                let (blank, from) = (self.search.text.trim().is_empty(), self.user().or(self.at));
                let hit = |(i, s): (usize, &Spot)| json!({"id": i.to_string(), "name": s.name, "kind": s.kind, "area": s.area, "away_m": from.map(|p| distance(p, s.at).round())});
                let results: Vec<_> = self.listed().iter().enumerate().map(hit).collect();
                view["search"] = json!({
                    "text": self.search.text,
                    "heading": if blank { "recent" } else { "results" },
                    "none": !blank && results.is_empty() && self.search.found.is_some(),
                    "results": (!results.is_empty()).then_some(results),
                });
            }
            Sheet::More => {
                let some = |all: Vec<Value>| (!all.is_empty()).then_some(all);
                let (lines, places): (Vec<_>, Vec<_>) = shelf.items.iter().partition(|i| i.kind.is_line());
                let line = |i: &About| json!({"id": i.id, "name": i.name, "kind": i.kind, "length_m": i.length_m});
                let place = |i: &About| json!({"id": i.id, "name": i.name, "icon": if i.kind == Kind::Area { "area" } else { "pin" }});
                view["contents"] = json!({"lines": some(lines.into_iter().map(line).collect()), "places": some(places.into_iter().map(place).collect())});
            }
            Sheet::Share => {
                let all = [("map", "map"), ("gpx", "file"), ("kml", "file"), ("geojson", "file")];
                view["formats"] = all[usize::from(item.is_some())..].iter().map(|(id, icon)| json!({"id": id, "icon": icon})).collect();
            }
            Sheet::Sure => view["sure"] = match (item.map(|i| &i.name), &self.track) {
                _ if self.doomed == Doomed::Drawing => json!({"kind": "drawing", "name": "", "n": 1}),
                (None, Some(t)) if self.doomed == Doomed::Track => json!({"kind": "item", "name": t.name, "n": 1}),
                (Some(name), _) => json!({"kind": "item", "name": name, "n": 1}),
                (None, _) => json!({"kind": "map", "name": shown.name, "n": shown.lines + shown.places}),
            },
        }
    }

    fn view(&self, shelf: &Shelf, saved: &[Area], loading: &[Loading], own: &[OwnLayer], phone: &Phone) -> Value {
        let allowed = self.gps == Gps::Allowed;
        let notice = self.notice(saved, loading, phone);
        // Without signal the map ends there, although terrain goes on a little.
        let edge = (phone.network == Network::None && !saved.is_empty()).then(|| saved.iter().map(|a| &a.shape.corners).collect::<Vec<_>>());
        let item = self.item.as_ref().and_then(|id| shelf.items.iter().find(|i| i.id == *id));
        let place = self.place.as_ref().filter(|_| item.is_none());
        let free = item.is_none() && place.is_none();
        let drawing = self.drawing.as_ref();
        let mut view = json!({
            "map": {
                "locate": allowed,
                "me": self.me.as_ref().filter(|_| allowed),
                "follow": allowed && self.kept.follow,
                "contours": self.on("contours"),
                "slope": self.on("slope"),
                "shade": self.on("shade"),
                "edge": edge,
                "drawing": drawing.map(|d| {
                    let corners = d.corners();
                    json!({"grips": corners, "corners": corners, "open": d.tool != Tool::Area || corners.len() < 3})
                }),
                "mark": place.map(|p| p.spot.at),
                // The map draws the file itself, again when the stamp changes.
                "items": {"file": shelf.file, "stamp": shelf.stamp, "tracks": self.on("tracks"), "places": self.on("places"), "chosen": item.map(|i| &i.id)},
                // Over our map, but under what the user made.
                "added": own.iter().filter(|l| self.on(&l.id)).map(|l| json!({"id": l.id, "tiles": l.tiles})).collect::<Vec<_>>(),
            },
            "notice": notice.map(|(key, tone, action)| json!({"key": key, "tone": tone, "action": action})),
            "sheet": (self.sheet != Sheet::None).then_some(self.sheet),
            "layers": {
                "terrain": TERRAIN.map(|(id, _)| json!({"id": id, "on": self.on(id)})),
                "mine": MINE.map(|id| json!({"id": id, "on": self.on(id)})),
                // Nothing behind this yet, so the layout leaves it out.
                "pictures": null,
                "own": layers::rows(own, Some(&|id| self.on(id))),
            },
            "name": shelf.shown.as_ref().map(|m| &m.name),
            "item": item.map(panel),
            "drawing": drawing.map(|d| d.tool),
            "route": drawing.filter(|_| free).map(|d| match d.item() {
                Some(i) => json!({"state": d.tool, "length_m": i.about().length_m.round()}),
                None => json!({"state": "start", "length_m": null}),
            }),
            "drawing_ready": drawing.is_some_and(|d| d.item().is_some()),
            "place": place.map(|p| {
                let from = self.user();
                json!({
                    "name": p.spot.name, "kind": p.spot.kind, "height_m": p.height_m, "picture": null,
                    "away_m": from.map(|me| distance(me, p.spot.at).round()), "bearing": from.map(|me| bearing(me, p.spot.at)),
                })
            }),
            // One panel at a time. The recording goes on behind the other.
            "track": self.track.as_ref().filter(|_| free && drawing.is_none()).map(|t| json!({
                "state": t.state, "time": clock(t.time_s), "length_m": t.length_m, "climb_m": t.climb_m, "name": t.name,
            })),
            "formats": null,
            // What the layout has and the app doesn't yet.
            "can": {"record": self.track.is_none(), "search": true, "draw": drawing.is_none()},
        });
        self.sheet(shelf, &mut view);
        view
    }
}

fn bearing(from: P, to: P) -> &'static str {
    let (east, north) = ((to[0] - from[0]) * from[1].to_radians().cos(), to[1] - from[1]);
    BEARINGS[((east.atan2(north).to_degrees() / 45.0).round() as i32).rem_euclid(8) as usize]
}

/// Hours and minutes.
fn clock(s: i64) -> String {
    format!("{}:{:02}", s / 3600, s / 60 % 60)
}

/// The panel of a thing; `about` is a key of `item_about`.
fn panel(i: &About) -> Value {
    let about = match (i.kind, i.time_s, i.climb_m, i.height_m) {
        (Kind::Area, ..) => "area",
        (Kind::Place, _, _, None) => "place",
        (Kind::Place, ..) => "high",
        (_, Some(_), Some(_), _) => "track",
        (_, Some(_), None, _) => "timed",
        (_, None, Some(_), _) => "climb",
        _ => "line",
    };
    json!({"name": i.name, "about": about, "time": i.time_s.map(clock), "length_m": i.length_m, "climb_m": i.climb_m.or(i.height_m)})
}

/// The place of the user that is nearest to `at`, if it is there.
fn at_own(own: &[About], at: P) -> Option<String> {
    let places = own.iter().filter(|i| i.kind == Kind::Place).map(|i| (distance(i.corners[0], at), &i.name));
    places.filter(|p| p.0 <= AT && !p.1.is_empty()).min_by(|a, b| a.0.total_cmp(&b.0)).map(|p| p.1.clone())
}

/// The corners around all of these.
fn around<'a>(all: impl Iterator<Item = &'a About>) -> Option<[P; 2]> {
    let both = |f: fn(f64, f64) -> f64, a: P, b: P| [f(a[0], b[0]), f(a[1], b[1])];
    all.map(|i| i.corners).reduce(|a, b| [both(f64::min, a[0], b[0]), both(f64::max, a[1], b[1])])
}

pub struct MapScreen {
    areas: Arc<Areas>,
    maps: Arc<Maps>,
    own: layers::Editor,
    state: State,
    recording: Option<Recording>,
    /// What is in the file that is being imported, once it is read, and its path.
    incoming: Arc<Mutex<Option<(String, Res<Map>)>>>,
    reading: String,
    names: Arc<Names>,
    /// The text of the last search that is done, and what it found.
    found: Arc<Mutex<(String, Vec<Spot>)>>,
}

impl MapScreen {
    pub fn new(areas: Arc<Areas>, maps: Arc<Maps>, own: Arc<OwnLayers>) -> Self {
        Self { own: layers::Editor::new(own, Arc::clone(&areas)), areas, maps, state: State::default(), recording: None, incoming: Arc::default(), reading: String::new(), names: Arc::default(), found: Arc::default() }
    }

    /// Moves the map to these things.
    fn fit(&mut self, pick: impl Fn(&About) -> bool, effects: &mut Vec<Value>) {
        if let Some(corners) = around(self.maps.shelf().items.iter().filter(|i| pick(i))) {
            self.go(corners, effects);
        }
    }

    fn go(&mut self, corners: [P; 2], effects: &mut Vec<Value>) {
        self.state.kept.follow = false;
        effects.push(json!({"do": "fit", "corners": corners}));
    }

    /// Works out a name for something between two places; `called` if there are none. Slow.
    fn name_for(&self, ends: [P; 2], between: String, called: String) -> impl FnOnce() -> String + Send + 'static {
        let (own, areas) = (self.maps.shelf().items, Arc::clone(&self.areas));
        move || match ends.map(|at| at_own(&own, at).or_else(|| names::here(&areas, at))) {
            [Some(a), Some(b)] if a != b => between.replace("{s}", &a).replace("{d}", &b),
            [Some(a), _] | [None, Some(a)] => a,
            [None, None] => called,
        }
    }

    /// Opens the panel of a place. Its height comes a moment later.
    fn place(&mut self, spot: Spot) -> Work {
        let (areas, at) = (Arc::clone(&self.areas), spot.at);
        (self.state.sheet, self.state.item, self.state.place) = (Sheet::None, None, Some(Place { spot, height_m: None }));
        Box::new(move || json!({"name": "height", "at": at, "metres": areas.height(at)}))
    }

    /// The events about finding, drawing and saving.
    fn find(&mut self, event: Event, effects: &mut Vec<Value>) -> Res<Option<Work>> {
        let s = &mut self.state;
        match event {
            Event::Draw => {
                (s.sheet, s.item, s.place, s.drawing) = (Sheet::None, None, None, Some(Drawing::default()));
                s.kept.follow = false; // the map must stay under the finger
            }
            Event::Tool { id } => {
                if let Some(d) = &mut s.drawing {
                    d.tool = id;
                }
            }
            Event::Point { at, grip: None } => {
                if let Some(d) = &mut s.drawing {
                    let mut corners = d.corners();
                    if d.tool == Tool::Point {
                        corners.clear();
                    }
                    corners.push(at);
                    d.steps.push(corners);
                }
            }
            Event::Grip { i, at, moving } => {
                if let Some(d) = &mut s.drawing {
                    let mut corners = d.corners();
                    if let Some(c) = corners.get_mut(i) {
                        *c = at;
                        d.steps.drag(corners, moving);
                    }
                }
            }
            Event::Undo => s.drawing.iter_mut().for_each(|d| d.steps.undo()),
            Event::Done { called, between } => {
                let Some(mut item) = s.drawing.as_ref().and_then(Drawing::item) else { return Ok(None) };
                let (id, line) = (item.id.clone(), item.kind.is_line());
                let about = item.about();
                let first = item.parts[0][0].at;
                item.name = if item.kind == Kind::Place { names::written(first) } else { called };
                let was = item.name.clone();
                let shelf = self.maps.shelf();
                self.maps.add(&shelf.shown.unwrap_or_default().id, vec![item.clone()])?;
                (s.drawing, s.item) = (None, Some(id.clone()));
                let ends = if line { [first, item.parts[0].last().unwrap().at] } else { [about.middle(); 2] };
                let name = self.name_for(ends, between, was.clone());
                return Ok(Some(Box::new(move || json!({"name": "better", "id": id, "was": was, "called": name()}))));
            }
            Event::Better { id, was, called } => {
                let shelf = self.maps.shelf();
                if was != called && shelf.items.iter().any(|i| i.id == id && i.name == was) {
                    self.maps.rename_item(&shelf.shown.unwrap_or_default().id, &id, &called)?;
                }
            }
            Event::Tapped { id: Some(id), .. } => (s.item, s.place) = (Some(id), None),
            Event::Tapped { called: Some(name), kind, at, .. } => return Ok(Some(self.place(Spot { name, kind: names::kind(&kind).into(), at, ..Spot::default() }))),
            Event::Tapped { .. } => (s.item, s.place) = (None, None),
            Event::Held { at } => return Ok(Some(self.place(Spot { name: names::written(at), kind: "point".into(), at, ..Spot::default() }))),
            Event::Height { at, metres } => {
                if let Some(p) = s.place.as_mut().filter(|p| p.spot.at == at) {
                    p.height_m = metres;
                }
            }
            Event::Save => {
                let Some(p) = &s.place else { return Ok(None) };
                let item = Item::place(&p.spot.name, p.spot.at, p.height_m);
                let id = item.id.clone();
                self.maps.add(&self.maps.shelf().shown.unwrap_or_default().id, vec![item])?;
                (s.item, s.place) = (Some(id), None);
            }
            Event::Search => (s.sheet, s.item, s.place, s.search) = (Sheet::Search, None, None, Search::default()),
            Event::Type { value } => {
                let text = value.trim().to_string();
                s.search.text = value;
                if let Some(at) = names::coordinates(&text) {
                    s.search.found = Some(vec![Spot { name: names::written(at), kind: "point".into(), at, ..Spot::default() }]);
                    return Ok(None);
                }
                if text.is_empty() {
                    s.search.found = None;
                    return Ok(None);
                }
                let shelf = self.maps.shelf();
                let map = shelf.shown.unwrap_or_default().name;
                let own = shelf.items.iter().map(|i| Spot { name: i.name.clone(), kind: "own".into(), at: i.middle(), area: map.clone(), id: Some(i.id.clone()) }).collect();
                let (from, areas) = (s.user().or(s.at).unwrap_or_default(), Arc::clone(&self.areas));
                let (all, found) = (Arc::clone(&self.names), Arc::clone(&self.found));
                return Ok(Some(Box::new(move || {
                    let hits = all.find(&areas, own, &text, from);
                    *found.lock().unwrap() = (text.clone(), hits);
                    json!({"name": "found", "text": text})
                })));
            }
            Event::Found { text } => {
                let found = self.found.lock().unwrap();
                // Else the user typed on.
                if text == s.search.text.trim() && found.0 == text {
                    s.search.found = Some(found.1.clone());
                }
            }
            Event::Areas => effects.push(json!({"do": "leave", "to": "settings"})),
            Event::Open { id } => {
                let Some(spot) = id.parse().ok().and_then(|i: usize| s.listed().get(i)).cloned() else { return Ok(None) };
                if let Some(id) = spot.id {
                    (s.sheet, s.item) = (Sheet::None, Some(id.clone()));
                    self.fit(|i| i.id == id, effects);
                    return Ok(None);
                }
                s.kept.recent.retain(|r| *r != spot);
                s.kept.recent.insert(0, spot.clone());
                s.kept.recent.truncate(RECENT);
                self.go([spot.at; 2], effects);
                return Ok(Some(self.place(spot)));
            }
            _ => {}
        }
        Ok(None)
    }

    /// The events about the recorded track.
    fn track(&mut self, event: Event, effects: &mut Vec<Value>) -> Res<Option<Work>> {
        let record = |on: bool| json!({"do": "record", "on": on});
        let trail = |r: &Recording| json!({"do": "trail", "all": r.line()});
        let s = &mut self.state;
        let Some(r) = &mut self.recording else {
            if matches!(event, Event::Record) {
                (s.kept.follow, s.nothing) = (true, false);
                if s.gps == Gps::Denied {
                    return Ok(None); // the notice says so
                }
                let new = Recording::start(&self.maps.track_file())?;
                effects.extend([trail(&new), record(true)]);
                self.recording = Some(new);
                if s.gps == Gps::Unasked {
                    effects.push(json!({"do": "ask_position"}));
                }
            }
            return Ok(None);
        };
        match event {
            Event::Fix(fix) => {
                if r.take(fix)? {
                    effects.push(json!({"do": "trail", "add": fix.at}));
                }
            }
            Event::Pause if r.phase() == Phase::On => {
                effects.push(record(false));
                r.pause()?;
                effects.push(trail(r));
            }
            Event::Resume if r.phase() == Phase::Paused => {
                effects.push(record(true));
                r.resume()?;
                effects.push(trail(r));
            }
            Event::Finish { called, between } if r.phase() != Phase::Done => {
                effects.push(record(false));
                r.finish()?;
                effects.push(trail(r));
                let Some(track) = r.track() else {
                    s.nothing = true;
                    return self.forget_track(effects).map(|()| None);
                };
                let ends = [track.parts.first().and_then(|p| p.first()), track.parts.last().and_then(|p| p.last())].map(|p| p.unwrap().at);
                self.go(track.about().corners, effects);
                let name = self.name_for(ends, between, called);
                return Ok(Some(Box::new(move || json!({"name": "named", "called": name()}))));
            }
            // Unless the user was faster.
            Event::Named { called } if r.phase() == Phase::Done && r.show().name.is_empty() => r.name(&called, true)?,
            Event::Name { value } if r.phase() == Phase::Done => r.name(&value, false)?,
            Event::Keep { called } if r.phase() == Phase::Done => {
                let Some(mut track) = r.track() else { return Ok(None) };
                let id = track.id.clone();
                if track.name.trim().is_empty() {
                    track.name = called;
                }
                self.maps.add(&self.maps.shelf().shown.unwrap_or_default().id, vec![track])?;
                self.forget_track(effects)?;
                self.state.item = Some(id);
            }
            _ => {}
        }
        Ok(None)
    }

    /// After the track was saved or given up.
    fn forget_track(&mut self, effects: &mut Vec<Value>) -> Res<()> {
        effects.push(json!({"do": "trail", "all": []}));
        self.recording.take().map_or(Ok(()), Recording::delete)
    }

    /// Shows another map.
    fn turn_to(&mut self, id: &str, effects: &mut Vec<Value>) -> Res<()> {
        self.maps.show(id)?;
        self.state.sheet = Sheet::None;
        self.state.item = None;
        self.fit(|_| true, effects);
        Ok(())
    }

    /// The events about named maps.
    fn book(&mut self, event: Event, effects: &mut Vec<Value>) -> Res<Option<Work>> {
        let shown = self.maps.shelf().shown.unwrap_or_default();
        let (s, maps) = (&mut self.state, Arc::clone(&self.maps));
        match event {
            Event::Maps => (s.sheet, s.item, s.place) = (Sheet::Maps, None, None),
            Event::More => (s.sheet, s.item, s.place) = (Sheet::More, None, None),
            Event::New => effects.push(json!({"do": "name", "id": "", "name": ""})),
            Event::Open { id } if s.sheet == Sheet::Maps => self.turn_to(&id, effects)?,
            Event::Open { id } => {
                (s.sheet, s.item) = (Sheet::None, Some(id.clone()));
                self.fit(|i| i.id == id, effects);
            }
            Event::Import { id: None } => effects.push(json!({"do": "pick"})),
            Event::File { path, called } => {
                (s.sheet, s.item, s.place) = (Sheet::Import, None, None);
                s.file = Incoming { name: called.clone(), state: "reading".into(), ..Incoming::default() };
                self.reading = path.clone();
                let incoming = Arc::clone(&self.incoming);
                return Ok(Some(Box::new(move || {
                    let map = read(Path::new(&path), &called);
                    *incoming.lock().unwrap() = Some((path, map));
                    json!({"name": "read"})
                })));
            }
            Event::Read => match &*self.incoming.lock().unwrap() {
                Some((path, map)) if *path == self.reading => {
                    let (tracks, places): (Vec<_>, Vec<_>) = map.iter().flat_map(|m| &m.items).partition(|i| i.kind.is_line());
                    let state = match map {
                        Err(_) => "failed",
                        Ok(m) if m.items.is_empty() => "empty",
                        Ok(_) => "ready",
                    };
                    s.file = Incoming { name: s.file.name.clone(), state: state.into(), tracks: tracks.len(), places: places.len() };
                }
                _ => {} // another file came since
            },
            Event::Import { id: Some(to) } => {
                let Some((_, Ok(map))) = self.incoming.lock().unwrap().take().filter(|(path, _)| *path == self.reading) else { return Ok(None) };
                let ids: Vec<_> = map.items.iter().map(|i| i.id.clone()).collect();
                if to == "new" {
                    let id = maps.create(map)?;
                    maps.show(&id)?;
                } else {
                    maps.add(&shown.id, map.items)?;
                }
                s.sheet = Sheet::None;
                self.fit(|i| ids.contains(&i.id), effects);
            }
            Event::Share => s.sheet = Sheet::Share,
            Event::Export { id: format } => {
                let item = s.item.clone();
                return Ok(Some(Box::new(move || {
                    let file = maps.export(&shown.id, item.as_deref(), format).ok();
                    json!({"name": "exported", "path": file.map(|f| f.to_string_lossy().into_owned())})
                })));
            }
            Event::Exported { path } => effects.push(json!({"do": "give", "path": path.ok_or("the file couldn't be written")?})),
            Event::Given { went: true } if s.sheet == Sheet::Share => s.sheet = Sheet::None,
            Event::Rename => {
                let item = s.item.as_ref().and_then(|id| self.maps.shelf().items.into_iter().find(|i| i.id == *id));
                let (id, name) = item.map_or((shown.id, shown.name), |i| (i.id, i.name));
                effects.push(json!({"do": "name", "id": id, "name": name}));
            }
            Event::Renamed { to, .. } if to.trim().is_empty() => {}
            Event::Renamed { id, to } if id.is_empty() => {
                let new = maps.create(Map { name: to.trim().into(), items: Vec::new() })?;
                match s.sheet {
                    Sheet::Move => self.hand_over(&shown.id, &new)?,
                    _ => self.turn_to(&new, effects)?,
                }
            }
            Event::Renamed { id, to } if id == shown.id => maps.rename(&id, to.trim())?,
            Event::Renamed { id, to } => maps.rename_item(&shown.id, &id, to.trim())?,
            Event::Delete | Event::Discard => {
                s.doomed = if matches!(event, Event::Discard) && s.item.is_none() { Doomed::Track } else { Doomed::Stored };
                s.sheet = Sheet::Sure;
            }
            Event::Sure => {
                let doomed = std::mem::take(&mut s.doomed);
                match &s.item {
                    _ if doomed == Doomed::Drawing => s.drawing = None,
                    None if doomed == Doomed::Track => {
                        s.sheet = Sheet::None;
                        return self.forget_track(effects).map(|()| None);
                    }
                    Some(item) => maps.delete_item(&shown.id, item)?,
                    None => maps.delete(&shown.id)?,
                }
                (s.sheet, s.item) = (Sheet::None, None);
            }
            Event::Move { id: None } => (s.sheet, s.copy) = (Sheet::Move, false),
            Event::Move { id: Some(to) } => self.hand_over(&shown.id, &to)?,
            Event::Copy => s.copy = !s.copy,
            _ => {}
        }
        Ok(None)
    }

    /// Moves the thing of the panel, or copies it.
    fn hand_over(&mut self, from: &str, to: &str) -> Res<()> {
        let s = &mut self.state;
        if let Some(item) = &s.item {
            self.maps.hand_over(from, item, to, s.copy)?;
        }
        s.sheet = Sheet::None;
        if !s.copy {
            s.item = None;
        }
        Ok(())
    }
}

impl Screen for MapScreen {
    fn handle(&mut self, event: &Value) -> Step {
        let mut effects = Vec::new();
        let (saved, loading, phone) = (self.areas.list(), self.areas.loading(), self.areas.phone());
        // The form lies over the rest; what comes from the phone meanwhile isn't for it.
        let mut work = self.own.handle(event, &mut effects);
        let event = if work.is_some() { &Value::Null } else { event };
        let s = &mut self.state;
        let before = s.kept.clone();
        match Event::deserialize(event).unwrap_or(Event::Other) {
            Event::Begin { kept, called } => {
                s.kept = kept.unwrap_or_default();
                s.unsaved = self.maps.begin(&called).is_err();
                self.recording = Recording::open(&self.maps.track_file());
                if let Some(r) = &self.recording {
                    effects.push(json!({"do": "trail", "all": r.line()}));
                    effects.extend((r.phase() == Phase::On).then(|| json!({"do": "record", "on": true})));
                }
            }
            Event::Gps { allowed } => {
                s.gps = allowed.map_or(Gps::Unasked, |yes| if yes { Gps::Allowed } else { Gps::Denied });
                // It began with the question. Without the permission there is nothing to record.
                match &self.recording {
                    Some(r) if r.phase() == Phase::On && s.gps == Gps::Denied && r.track().is_none() => {
                        effects.push(json!({"do": "record", "on": false}));
                        self.state.unsaved = self.forget_track(&mut effects).is_err();
                    }
                    Some(r) if r.phase() == Phase::On && s.gps == Gps::Allowed => effects.push(json!({"do": "record", "on": true})),
                    _ => {}
                }
            }
            Event::Position(me) => s.me = Some(me),
            Event::Moved { at, zoom, by_user } => {
                (s.at, s.zoom) = (Some(at), zoom);
                // While the map does follow, this may be a change of zoom only. `LetGo` tells.
                if by_user && s.gps != Gps::Allowed {
                    s.kept.follow = false;
                }
                s.nothing &= !by_user;
            }
            Event::LetGo => s.kept.follow = false,
            Event::Locate => {
                s.kept.follow = true;
                if s.gps == Gps::Unasked {
                    effects.push(json!({"do": "ask_position"}));
                }
            }
            Event::Layers => s.sheet = Sheet::Layers,
            Event::Layer { id } => {
                let on = !s.on(&id);
                s.kept.layers.insert(id, on);
            }
            Event::Close => s.close(),
            Event::Notice => effects.extend(match s.notice(&saved, &loading, &phone) {
                Some(("gps_off", ..)) => Some(json!({"do": "phone_settings"})),
                Some(("edge", ..)) => Some(json!({"do": "leave", "to": "settings"})),
                Some(("unsaved", ..)) => Some(json!({"do": "open", "screen": "area"})),
                _ => None,
            }),
            Event::Other => {}
            other => {
                // These come by themselves, also while another problem shows.
                let fix = matches!(other, Event::Fix(_) | Event::Height { .. } | Event::Found { .. } | Event::Better { .. });
                let done = match other {
                    Event::Record | Event::Fix(_) | Event::Pause | Event::Resume | Event::Finish { .. } | Event::Named { .. } | Event::Name { .. } | Event::Keep { .. } => self.track(other, &mut effects),
                    Event::Draw | Event::Tool { .. } | Event::Point { .. } | Event::Grip { .. } | Event::Undo | Event::Done { .. } | Event::Better { .. } => self.find(other, &mut effects),
                    Event::Tapped { .. } | Event::Held { .. } | Event::Height { .. } | Event::Save | Event::Search | Event::Type { .. } | Event::Found { .. } | Event::Areas => self.find(other, &mut effects),
                    Event::Open { .. } if self.state.sheet == Sheet::Search => self.find(other, &mut effects),
                    _ => self.book(other, &mut effects),
                };
                match (&done, fix) {
                    (Err(_), false) => (self.state.sheet, self.state.unsaved) = (Sheet::None, true), // the notice stands below the sheet
                    (Err(_), true) => self.state.unsaved = true,
                    (Ok(_), false) => self.state.unsaved = false,
                    (Ok(_), true) => {}
                }
                work = Some(done.unwrap_or(None));
            }
        }
        let s = &mut self.state;
        s.track = self.recording.as_ref().map(Recording::show);
        if s.kept != before {
            effects.push(json!({"do": "keep", "screen": "map", "state": s.kept}));
        }
        let mut view = s.view(&self.maps.shelf(), &saved, &loading, &self.own.layers.list(), &phone);
        self.own.form.iter().for_each(|f| f.show(&mut view));
        Step { effects, work: work.flatten(), ..Step::new(view) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Deserialize)]
    struct Given {
        state: State,
        maps: Shelf,
        saved: Vec<Area>,
        #[serde(default)]
        own: Vec<OwnLayer>,
        form: Option<layers::Form>,
        phone: Phone,
    }

    /// The recorded states of the screen, without what the app doesn't do yet and what only the gallery's picture needs.
    #[test]
    fn shows_the_recorded_states() {
        let run = |given: Value| {
            let g = Given::deserialize(given).unwrap();
            let mut view = g.state.view(&g.maps, &g.saved, &[], &g.own, &g.phone);
            g.form.iter().for_each(|f| f.show(&mut view));
            view
        };
        let skip = ["image", "marks", "route", "pictures", "items", "added", "picture", "can"];
        assert_eq!(super::super::scenarios::check("map", &skip, run), 33);
    }
}
