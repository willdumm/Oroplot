//! The map, and later what belongs to the named map it shows. Layout: `app/ui/screens/map.json`.

use super::{Screen, Step};
use crate::areas::{Area, Areas, Loading, Network, Phone};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;

/// The layers every map has, and whether they show at first.
const TERRAIN: [(&str, bool); 3] = [("contours", true), ("slope", false), ("shade", true)];
/// From this zoom on the user looks at a place, not for one, and is told that it isn't saved.
const CLOSE: f64 = 11.0;
/// A position that may be wrong by more than this, in metres, is called rough.
const ROUGH: f64 = 100.0;

type P = [f64; 2];

#[derive(Deserialize)]
#[serde(tag = "name", rename_all = "snake_case")]
enum Event {
    /// The start, with the last `state` of the effect `keep`.
    Begin { kept: Option<Kept> },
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
    /// The layers are open.
    layers: bool,
}

impl State {
    fn on(&self, layer: &str) -> bool {
        let first = TERRAIN.iter().any(|(id, on)| *id == layer && *on);
        self.kept.layers.get(layer).copied().unwrap_or(first)
    }

    /// The key of `map_notice` and `map_notice_do`, the tone, and whether it has a button.
    fn notice(&self, saved: &[Area], loading: &[Loading], phone: &Phone) -> Option<(&'static str, &'static str, bool)> {
        let inside = |area: &Area| self.at.is_none_or(|p| area.shape.holds(p));
        let outside = !saved.iter().any(inside);
        let (offline, follow) = (phone.network == Network::None, self.kept.follow);
        match &self.me {
            _ if follow && self.gps == Gps::Denied => Some(("gps_off", "warn", true)),
            _ if offline && outside && saved.is_empty() => self.at.map(|_| ("none_saved", "warn", false)),
            _ if offline && outside => Some(("edge", "warn", true)),
            Some(me) if follow && me.error_m > ROUGH => Some(("gps_rough", "plain", false)),
            _ if !offline && outside && self.zoom >= CLOSE && !loading.iter().any(|l| inside(&l.area)) => Some(("unsaved", "plain", true)),
            _ => None,
        }
    }

    fn view(&self, saved: &[Area], loading: &[Loading], phone: &Phone) -> Value {
        let allowed = self.gps == Gps::Allowed;
        let notice = self.notice(saved, loading, phone);
        // Without signal the map ends there, although terrain goes on a little.
        let edge = (phone.network == Network::None && !saved.is_empty()).then(|| saved.iter().map(|a| &a.shape.corners).collect::<Vec<_>>());
        json!({
            "map": {
                "locate": allowed,
                "me": self.me.as_ref().filter(|_| allowed),
                "follow": allowed && self.kept.follow,
                "contours": self.on("contours"),
                "slope": self.on("slope"),
                "shade": self.on("shade"),
                "edge": edge,
            },
            "notice": notice.map(|(key, tone, action)| json!({"key": key, "tone": tone, "action": action})),
            "sheet": self.layers.then_some("layers"),
            "layers": {
                "terrain": TERRAIN.map(|(id, _)| json!({"id": id, "on": self.on(id)})),
                // Nothing behind these yet, so the layout leaves them out.
                "mine": null,
                "pictures": null,
                "own": null,
            },
            "name": null,
        })
    }
}

pub struct MapScreen {
    areas: Arc<Areas>,
    state: State,
}

impl MapScreen {
    pub fn new(areas: Arc<Areas>) -> Self {
        Self { areas, state: State::default() }
    }
}

impl Screen for MapScreen {
    fn handle(&mut self, event: &Value) -> Step {
        let (s, mut effects) = (&mut self.state, Vec::new());
        let (saved, loading, phone) = (self.areas.list(), self.areas.loading(), self.areas.phone());
        let before = s.kept.clone();
        match Event::deserialize(event).unwrap_or(Event::Other) {
            Event::Begin { kept } => s.kept = kept.unwrap_or_default(),
            Event::Gps { allowed } => s.gps = allowed.map_or(Gps::Unasked, |yes| if yes { Gps::Allowed } else { Gps::Denied }),
            Event::Position(me) => s.me = Some(me),
            Event::Moved { at, zoom, by_user } => {
                (s.at, s.zoom) = (Some(at), zoom);
                // While the map does follow, this may be a change of zoom only. `LetGo` tells.
                if by_user && s.gps != Gps::Allowed {
                    s.kept.follow = false;
                }
            }
            Event::LetGo => s.kept.follow = false,
            Event::Locate => {
                s.kept.follow = true;
                if s.gps == Gps::Unasked {
                    effects.push(json!({"do": "ask_position"}));
                }
            }
            Event::Layers => s.layers = true,
            Event::Layer { id } => {
                let on = !s.on(&id);
                s.kept.layers.insert(id, on);
            }
            Event::Close => s.layers = false,
            Event::Notice => effects.extend(match s.notice(&saved, &loading, &phone) {
                Some(("gps_off", ..)) => Some(json!({"do": "phone_settings"})),
                Some(("edge", ..)) => Some(json!({"do": "leave", "to": "settings"})),
                Some(("unsaved", ..)) => Some(json!({"do": "open", "screen": "area"})),
                _ => None,
            }),
            Event::Other => {}
        }
        if s.kept != before {
            effects.push(json!({"do": "keep", "screen": "map", "state": s.kept}));
        }
        Step { effects, ..Step::new(s.view(&saved, &loading, &phone)) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Deserialize)]
    struct Given {
        state: State,
        saved: Vec<Area>,
        phone: Phone,
    }

    /// The recorded states of the screen, without what the app doesn't do yet and what only the gallery's picture needs.
    #[test]
    fn shows_the_recorded_states() {
        let run = |given: Value| {
            let g = Given::deserialize(given).unwrap();
            g.state.view(&g.saved, &[], &g.phone)
        };
        let skip = ["image", "marks", "route", "name", "mine", "pictures", "own", "item", "formats", "drawing", "place", "track"];
        assert_eq!(super::super::scenarios::check("map", &skip, run), 9);
    }
}
