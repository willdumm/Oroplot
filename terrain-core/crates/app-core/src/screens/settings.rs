//! Saved areas and, later, the rest of the settings. Layout: `app/ui/screens/settings.json`.

use super::{notice, with, Screen, Step, Work};
use crate::areas::{Area, Areas, Loading, Mode, Network, Phone, Stop};
use crate::Res;
use serde::Deserialize;
use serde_json::{json, Value};
use std::sync::Arc;

#[derive(Deserialize)]
#[serde(tag = "name", rename_all = "snake_case")]
enum Event {
    New,
    Open { id: String },
    Close,
    /// The button of an area; what it does depends on the area's state.
    Area { id: String },
    Change,
    Rename,
    Renamed { id: String, to: String },
    Delete,
    Sure,
    /// [`Areas::renew`] is done.
    Renewed,
    #[serde(other)]
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Sheet {
    #[default]
    None,
    Area,
    Sure,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct State {
    sheet: Sheet,
    /// The area the sheet is about.
    chosen: String,
    /// The area that is being planned again.
    renewing: Option<String>,
}

/// An area as the list knows it: saved, loading, or saved while a newer one loads.
struct Entry<'a> {
    area: &'a Area,
    saved: bool,
    loading: Option<&'a Loading>,
}

fn entries<'a>(saved: &'a [Area], loading: &'a [Loading]) -> Vec<Entry<'a>> {
    let find = |id: &str| loading.iter().find(|l| l.area.id == id);
    let mut all: Vec<_> = saved.iter().map(|area| Entry { area, saved: true, loading: find(&area.id) }).collect();
    let fresh = loading.iter().filter(|l| saved.iter().all(|a| a.id != l.area.id));
    all.extend(fresh.map(|l| Entry { area: &l.area, saved: false, loading: Some(l) }));
    all
}

/// What is happening to an area: keys of `area_state` and `area_do`.
fn situation(l: &Loading, phone: &Phone, renewing: Option<&str>) -> &'static str {
    match (l.mode, l.stop) {
        _ if renewing == Some(&l.area.id) => "renewing",
        (Mode::Held, _) => "held",
        _ if l.progress.left() > phone.free => "failed",
        (_, Some(_)) => "stopped",
        _ if phone.network == Network::None => "paused",
        (Mode::Wifi, _) if phone.network == Network::Mobile => "wifi",
        _ => "loading",
    }
}

fn bytes(area: &Area) -> u64 {
    area.layers.iter().map(|l| l.bytes).sum()
}

impl Entry<'_> {
    fn row(&self, state: &str) -> Value {
        let (got, of) = self.loading.map_or((bytes(self.area), bytes(self.area)), |l| (l.progress.got, l.progress.of));
        json!({
            "id": self.area.id,
            "name": self.area.name,
            "state": state,
            "bytes": of,
            "got": got,
            "day": self.area.saved,
            "thumb": null,
            "progress": self.loading.map(|_| (got as f64 / of.max(1) as f64 * 100.0).round() / 100.0),
            "tone": if matches!(state, "failed" | "stopped") { "warn" } else { "plain" },
            "action": !matches!(state, "ready" | "paused" | "renewing"),
        })
    }
}

fn view(state: &State, saved: &[Area], loading: &[Loading], phone: &Phone) -> Value {
    let all = entries(saved, loading);
    let now = |e: &Entry| e.loading.map_or("ready", |l| situation(l, phone, state.renewing.as_deref()));
    let missing = loading.iter().filter(|l| l.mode != Mode::Held).map(|l| l.progress.left().saturating_sub(phone.free)).max();
    let mut view = json!({
        "notice": match missing {
            Some(more) if more > 0 => notice("full", "warn", Some(more)),
            _ if all.iter().any(|e| now(e) == "loading") => notice("background", "plain", None),
            _ => Value::Null,
        },
        "used": saved.iter().map(bytes).sum::<u64>() + loading.iter().map(|l| l.progress.got).sum::<u64>(),
        "free": phone.free,
        "areas": (!all.is_empty()).then(|| all.iter().map(|e| e.row(now(e))).collect::<Vec<_>>()),
        // Nothing behind these yet, so the layout leaves them out.
        "own": null,
        "units": null,
        "sheet": null,
    });
    let Some(e) = all.iter().find(|e| e.area.id == state.chosen) else { return view };
    match state.sheet {
        Sheet::None => {}
        Sheet::Area => {
            view["sheet"] = "area".into();
            view["area"] = json!({
                "name": e.area.name,
                "bytes": e.loading.map_or(bytes(e.area), |l| l.progress.of),
                "day": e.area.saved,
                "level": e.area.level,
                "with": with(e.area.layers.iter().map(|l| &*l.id)),
                "can_rename": e.saved,
                "can_share": false,
            });
        }
        Sheet::Sure => {
            view["sheet"] = "sure".into();
            // No photos are kept yet, so none can depend on the area.
            view["sure"] = json!({"kind": if e.saved { "area_alone" } else { "download" }, "name": e.area.name, "n": 0});
        }
    }
    view
}

pub struct Settings {
    areas: Arc<Areas>,
    state: State,
}

impl Settings {
    pub fn new(areas: Arc<Areas>) -> Self {
        Self { areas, state: State::default() }
    }

    /// Pause, go on, or try again.
    fn press(&mut self, id: String, effects: &mut Vec<Value>) -> Res<Option<Work>> {
        let loading = self.areas.loading();
        let Some(l) = loading.iter().find(|l| l.area.id == id) else { return Ok(None) };
        let mode = match situation(l, &self.areas.phone(), self.state.renewing.as_deref()) {
            "loading" => Mode::Held,
            "held" => Mode::Wifi,
            "wifi" => Mode::Mobile,
            "stopped" if l.stop == Some(Stop::Changed) => {
                self.state.renewing = Some(id.clone());
                let areas = Arc::clone(&self.areas);
                return Ok(Some(Box::new(move || {
                    let _ = areas.renew(&id); // if it failed, the area still says that it stopped
                    json!({"name": "renewed"})
                })));
            }
            "stopped" | "failed" => l.mode,
            _ => return Ok(None),
        };
        self.areas.set_mode(&id, mode)?;
        effects.push(json!({"do": "fetch"}));
        // All parts may be here already, and only the last step have failed.
        if self.areas.settle(&id)? {
            effects.push(json!({"do": "map"}));
        }
        Ok(None)
    }

    fn act(&mut self, event: Event, effects: &mut Vec<Value>) -> Res<Option<Work>> {
        let chosen = self.state.chosen.clone();
        match event {
            Event::New => effects.push(json!({"do": "open", "screen": "area"})),
            Event::Open { id } => self.state = State { sheet: Sheet::Area, chosen: id, renewing: self.state.renewing.take() },
            Event::Close => self.state.sheet = if self.state.sheet == Sheet::Sure { Sheet::Area } else { Sheet::None },
            Event::Area { id } => return self.press(id, effects),
            Event::Change => {
                self.state.sheet = Sheet::None;
                effects.push(json!({"do": "open", "screen": "area", "id": chosen}));
            }
            Event::Rename => {
                let name = self.areas.list().into_iter().find(|a| a.id == chosen).map(|a| a.name);
                effects.push(json!({"do": "name", "id": chosen, "name": name}));
            }
            Event::Renamed { id, to } if !to.trim().is_empty() => self.areas.rename(&id, to.trim())?,
            Event::Delete => self.state.sheet = Sheet::Sure,
            Event::Sure => {
                self.state.sheet = Sheet::None;
                self.areas.delete(&chosen)?;
                effects.extend([json!({"do": "fetch"}), json!({"do": "map"})]);
            }
            Event::Renewed => {
                self.state.renewing = None;
                effects.push(json!({"do": "fetch"}));
            }
            Event::Renamed { .. } | Event::Other => {}
        }
        Ok(None)
    }
}

impl Screen for Settings {
    fn handle(&mut self, event: &Value) -> Step {
        let mut effects = Vec::new();
        let event = Event::deserialize(event).unwrap_or(Event::Other);
        // What failed shows in the list: the area is as it was.
        let work = self.act(event, &mut effects).unwrap_or(None);
        let view = view(&self.state, &self.areas.list(), &self.areas.loading(), &self.areas.phone());
        Step { effects, work, ..Step::new(view) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Deserialize)]
    struct Given {
        #[serde(default)]
        state: State,
        saved: Vec<Area>,
        #[serde(default)]
        loading: Vec<Loading>,
        phone: Phone,
    }

    /// The recorded states of the screen, without what the app doesn't do yet.
    #[test]
    fn shows_the_recorded_states() {
        let run = |given: Value| {
            let g = Given::deserialize(given).unwrap();
            view(&g.state, &g.saved, &g.loading, &g.phone)
        };
        assert_eq!(super::super::scenarios::check("settings", &["thumb", "own", "units"], run), 11);
    }
}
