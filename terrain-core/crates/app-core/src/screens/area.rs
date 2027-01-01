//! Choosing an area to save. Layout: `app/ui/screens/area.json`.

use super::{notice, with, Screen, Step, Work};
use crate::areas::{Areas, Choice, Network, Phone, Shape, Survey, TOO_LARGE};
use engine::oriented_photo::id_text;
use serde::Deserialize;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};

const LEVELS: [&str; 3] = ["light", "standard", "fine"];
/// Side of the rectangle at the start.
const SIDE_KM: f64 = 40.0;
/// Smallest side of a rectangle, in degrees.
const NARROWEST: f64 = 0.01;
/// More than this is too much for one area.
const MOST: u64 = 2_000_000_000;

type P = [f64; 2];

/// A name on the map, which a new area can take over.
#[derive(Deserialize)]
struct Place {
    name: String,
    at: P,
}

#[derive(Deserialize)]
#[serde(tag = "name", rename_all = "snake_case")]
enum Event {
    /// The start: where the map was.
    Begin { at: P },
    Look,
    Shape { id: String },
    /// The user moved the map to `at`; `moving` until the finger is lifted.
    Moved {
        at: P,
        #[serde(default)]
        moving: bool,
    },
    /// The grip with this number of the view's `map.grips` was dragged to `at`.
    Grip {
        i: usize,
        at: P,
        #[serde(default)]
        moving: bool,
    },
    /// A tap on the map, and on which grip.
    Point { at: P, grip: Option<usize> },
    Undo,
    Level { id: String },
    Include { id: String },
    Close,
    /// `places` are the names on the map, `called` is the word for an area without one, `random` has 53 bits.
    Save {
        #[serde(default)]
        places: Vec<Place>,
        called: String,
        random: u64,
    },
    Surveyed,
    Started { well: bool },
    Back,
    #[serde(other)]
    Other,
}

/// Corners drawn by hand.
#[derive(Debug, Clone, PartialEq, Default, Deserialize)]
struct Ring {
    corners: Vec<P>,
    closed: bool,
}

/// Bytes of each layer at each level.
type Sizes = Vec<(String, BTreeMap<String, u64>)>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Asking {
    #[default]
    Done,
    /// The sizes are being worked out.
    Running,
    Failed,
    TooLarge,
}

#[derive(Deserialize)]
#[serde(default)]
struct State {
    drawn: bool,
    /// West, south, east, north.
    rect: [f64; 4],
    /// Each step of drawing; the last one counts.
    rings: Vec<Ring>,
    /// The last step is a drag that goes on.
    dragging: bool,
    level: String,
    left_out: BTreeSet<String>,
    include: bool,
    /// Of the last shape that could be looked up.
    sizes: Sizes,
    asking: Asking,
}

impl Default for State {
    fn default() -> Self {
        Self {
            drawn: false,
            rect: [0.0; 4],
            rings: Vec::new(),
            dragging: false,
            level: LEVELS[1].into(),
            left_out: BTreeSet::new(),
            include: false,
            sizes: Vec::new(),
            asking: Asking::Done,
        }
    }
}

impl State {
    fn ring(&self) -> Ring {
        self.rings.last().cloned().unwrap_or_default()
    }

    /// The shape to save, if it is finished.
    fn shape(&self) -> Option<Shape> {
        if !self.drawn {
            let [w, s, e, n] = self.rect;
            return Some(Shape::rect(w, s, e, n));
        }
        let Ring { corners, closed } = self.ring();
        closed.then_some(Shape { corners, rect: false })
    }

    /// Around the south-west corner and on to the east, with the middles of the sides between the corners.
    fn grips(&self) -> Vec<P> {
        if self.drawn {
            return self.ring().corners;
        }
        let [w, s, e, n] = self.rect;
        let (x, y) = ((w + e) / 2.0, (s + n) / 2.0);
        vec![[w, s], [x, s], [e, s], [e, y], [e, n], [x, n], [w, n], [w, y]]
    }

    fn drag(&mut self, i: usize, [x, y]: P, moving: bool) {
        if self.drawn {
            let mut ring = self.ring();
            let Some(c) = ring.corners.get_mut(i) else { return };
            *c = [x, y];
            // One step for undo, however long the drag was.
            if std::mem::replace(&mut self.dragging, moving) {
                self.rings.pop();
            }
            self.rings.push(ring);
            return;
        }
        let [w, s, e, n] = &mut self.rect;
        let y = y.clamp(-85.0, 85.0);
        match i {
            0 | 6 | 7 => *w = x.min(*e - NARROWEST),
            2..=4 => *e = x.max(*w + NARROWEST),
            _ => {}
        }
        match i {
            0..=2 => *s = y.min(*n - NARROWEST),
            4..=6 => *n = y.max(*s + NARROWEST),
            _ => {}
        }
    }

    fn layers(&self) -> impl Iterator<Item = &(String, BTreeMap<String, u64>)> {
        self.sizes.iter().filter(|(id, _)| !self.left_out.contains(id))
    }

    fn bytes(&self) -> Option<u64> {
        (!self.sizes.is_empty()).then(|| self.layers().filter_map(|(_, by)| by.get(&self.level)).sum())
    }

    fn view(&self, phone: &Phone) -> Value {
        let (ring, bytes, known) = (self.ring(), self.bytes(), self.asking == Asking::Done);
        let open = self.drawn && !ring.closed;
        let with = if self.sizes.is_empty() { "basic" } else { with(self.layers().map(|(id, _)| &**id)) };
        let large = self.asking == Asking::TooLarge || bytes.is_some_and(|b| b > MOST);
        let full = bytes.is_some_and(|b| b > phone.free);
        // The first that applies.
        let (key, enabled, note) = if open {
            ("finish", false, notice("drawing", "plain", None))
        } else if self.asking == Asking::Running {
            ("sizing", false, Value::Null)
        } else if self.asking == Asking::Failed {
            let why = if phone.network == Network::None { "offline" } else { "server" };
            ("again", phone.network != Network::None, notice(why, "warn", None))
        } else if large {
            ("zoom", false, notice("large", "warn", None))
        } else if with == "none" {
            ("nothing", false, Value::Null)
        } else if full {
            ("save", false, notice("full", "warn", Some(phone.free)))
        } else {
            let note = match (with, phone.network) {
                ("map", _) => notice("no_terrain", "warn", None),
                (_, Network::Mobile) => notice("mobile", "plain", None),
                _ => Value::Null,
            };
            (if phone.network == Network::Wifi { "save" } else { "later" }, true, note)
        };
        let corners = if self.drawn { ring.corners } else { self.shape().map(|s| s.corners).unwrap_or_default() };
        let [w, s, e, n] = self.rect;
        json!({
            "shape": if self.drawn { "draw" } else { "rect" },
            "map": {"corners": corners, "grips": self.grips(), "open": open, "warn": large && known, "centre": (!self.drawn).then_some([(w + e) / 2.0, (s + n) / 2.0])},
            "level": self.level,
            "with": with,
            "sheet": self.include.then_some("include"),
            "levels": LEVELS.map(|l| json!({"id": l, "on": l == self.level})),
            "parts": self.sizes.iter().map(|(id, by)| json!({"id": id, "bytes": by.get(&self.level), "on": !self.left_out.contains(id)})).collect::<Vec<_>>(),
            "can_undo": !self.rings.is_empty() && self.drawn,
            "notice": note,
            "primary": {"key": key, "bytes": bytes, "enabled": enabled},
        })
    }
}

/// An area that is being changed keeps its ID and name.
struct Known {
    id: String,
    name: String,
}

pub struct AreaScreen {
    areas: Arc<Areas>,
    known: Option<Known>,
    state: State,
    /// Counts the questions for sizes, because only the answer to the last one matters.
    asked: u32,
    found: Arc<Mutex<Option<(u32, Result<Survey, String>)>>>,
    survey: Option<Arc<Survey>>,
}

impl AreaScreen {
    /// For a new area, or to change the one with this `id`.
    pub fn new(areas: Arc<Areas>, id: Option<&str>) -> Self {
        let mut state = State::default();
        let all = areas.list().into_iter().chain(areas.loading().into_iter().map(|l| l.area));
        let known = id.and_then(|id| all.into_iter().find(|a| a.id == id)).map(|a| {
            state.level = a.level;
            state.drawn = !a.shape.rect;
            state.left_out = areas.planner().layers().filter(|l| a.layers.iter().all(|s| s.id != *l)).map(String::from).collect();
            state.rect = a.shape.bounds(0.0);
            if state.drawn {
                state.rings = vec![Ring { corners: a.shape.corners, closed: true }];
            }
            Known { id: a.id, name: a.name }
        });
        Self { areas, known, state, asked: 0, found: Arc::default(), survey: None }
    }

    /// Looks up the sizes of the present shape.
    fn ask(&mut self) -> Option<Work> {
        self.asked += 1; // also so that an answer for an older shape doesn't count
        self.survey = None;
        self.state.asking = Asking::Done;
        let shape = self.state.shape()?;
        self.state.asking = Asking::Running;
        let (areas, found, n) = (Arc::clone(&self.areas), Arc::clone(&self.found), self.asked);
        Some(Box::new(move || {
            *found.lock().unwrap() = Some((n, areas.planner().survey(&shape)));
            json!({"name": "surveyed"})
        }))
    }

    fn surveyed(&mut self) {
        let Some((n, answer)) = self.found.lock().unwrap().take() else { return };
        if n != self.asked {
            return;
        }
        self.state.asking = match answer {
            Ok(survey) => {
                let by = |layer: &str| LEVELS.iter().map(|l| (l.to_string(), survey.bytes(layer, l))).collect();
                self.state.sizes = self.areas.planner().layers().map(|l| (l.to_string(), by(l))).collect();
                self.survey = Some(Arc::new(survey));
                Asking::Done
            }
            Err(e) if e == TOO_LARGE => Asking::TooLarge,
            Err(_) => Asking::Failed,
        };
    }

    fn save(&self, places: Vec<Place>, called: &str, random: u64) -> Option<Work> {
        let (shape, survey, areas) = (self.state.shape()?, Arc::clone(self.survey.as_ref()?), Arc::clone(&self.areas));
        let (id, name) = match &self.known {
            Some(k) => (k.id.clone(), k.name.clone()),
            None => (id_text(random), nearest(places, &shape).unwrap_or_else(|| format!("{called} {}", areas.list().len() + areas.loading().len() + 1))),
        };
        let layers = self.state.layers().map(|(id, _)| id.clone()).collect();
        let choice = Choice { id, name, level: self.state.level.clone(), layers, saved: areas.phone().today };
        Some(Box::new(move || json!({"name": "started", "well": areas.start(&survey, choice).is_ok()})))
    }
}

/// The name nearest to the middle of the shape, if it is inside its box.
fn nearest(places: Vec<Place>, shape: &Shape) -> Option<String> {
    let [w, s, e, n] = shape.bounds(0.0);
    let squeeze = ((s + n) / 2.0).to_radians().cos();
    let far = |p: &Place| ((p.at[0] - (w + e) / 2.0) * squeeze).hypot(p.at[1] - (s + n) / 2.0);
    let inside = places.into_iter().filter(|p| !p.name.is_empty() && (w..=e).contains(&p.at[0]) && (s..=n).contains(&p.at[1]));
    inside.min_by(|a, b| far(a).total_cmp(&far(b))).map(|p| p.name)
}

impl Screen for AreaScreen {
    fn handle(&mut self, event: &Value) -> Step {
        let (mut effects, mut work) = (Vec::new(), None);
        match Event::deserialize(event).unwrap_or(Event::Other) {
            Event::Begin { at: [x, y] } => {
                if self.known.is_none() {
                    let dy = SIDE_KM / 2.0 / 111.2;
                    let dx = dy / y.to_radians().cos().max(0.1);
                    self.state.rect = [x - dx, (y - dy).max(-85.0), x + dx, (y + dy).min(85.0)];
                }
                work = self.ask();
            }
            // A signal may have come back.
            Event::Look if self.state.asking == Asking::Failed && self.areas.phone().network != Network::None => work = self.ask(),
            Event::Shape { id } if (id == "draw") != self.state.drawn => {
                self.state.drawn = id == "draw";
                work = self.ask();
            }
            Event::Moved { at: [x, y], moving } if !self.state.drawn => {
                let [w, s, e, n] = self.state.rect;
                let (dx, dy) = ((e - w) / 2.0, (n - s) / 2.0);
                let y = y.clamp(dy - 85.0, 85.0 - dy);
                self.state.rect = [x - dx, y - dy, x + dx, y + dy];
                work = if moving { None } else { self.ask() };
            }
            Event::Grip { i, at, moving } => {
                self.state.drag(i, at, moving);
                work = if moving { None } else { self.ask() };
            }
            Event::Point { at, grip } if self.state.drawn => {
                let mut ring = self.state.ring();
                match grip {
                    _ if ring.closed => {}
                    Some(0) if ring.corners.len() > 2 => {
                        ring.closed = true;
                        self.state.rings.push(ring);
                        work = self.ask();
                    }
                    Some(_) => {}
                    None => {
                        ring.corners.push(at);
                        self.state.rings.push(ring);
                    }
                }
            }
            Event::Undo if self.state.drawn => {
                self.state.rings.pop();
                work = self.ask();
            }
            Event::Level { id } if LEVELS.contains(&&*id) => self.state.level = id,
            Event::Include { id } if id == "open" => self.state.include = true,
            Event::Include { id } => {
                if !self.state.left_out.remove(&id) {
                    self.state.left_out.insert(id);
                }
            }
            Event::Close => self.state.include = false,
            Event::Save { .. } if self.state.asking == Asking::Failed => work = self.ask(),
            Event::Save { places, called, random } => work = self.save(places, &called, random),
            Event::Surveyed => self.surveyed(),
            Event::Started { well: true } => effects.extend([json!({"do": "fetch"}), json!({"do": "leave", "to": "settings"})]),
            Event::Started { well: false } => self.state.asking = Asking::Failed,
            Event::Back => effects.push(json!({"do": "leave"})),
            _ => {}
        }
        Step { effects, work, ..Step::new(self.state.view(&self.areas.phone())) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Deserialize)]
    struct Given {
        state: State,
        phone: Phone,
    }

    /// The map differs: the gallery draws on a picture.
    #[test]
    fn shows_the_recorded_states() {
        let run = |given: Value| {
            let g = Given::deserialize(given).unwrap();
            g.state.view(&g.phone)
        };
        assert_eq!(super::super::scenarios::check("area", &["map"], run), 13);
    }
}
