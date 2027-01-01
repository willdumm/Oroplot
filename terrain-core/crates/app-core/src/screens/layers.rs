//! The user's own layers in the map's list of layers and in the settings: one form for both. Layout: `app/ui/parts/add-layer.json`.

use super::Work;
use crate::areas::Areas;
use crate::layers::{ask, called, read, Address, OwnLayer, OwnLayers, Tiles, Wrong};
use serde::Deserialize;
use serde_json::{json, Value};
use std::sync::Arc;

#[derive(Deserialize)]
#[serde(tag = "name", rename_all = "snake_case")]
enum Event {
    LayerAdd,
    /// Opens the form for the layer `id`.
    Edit { id: String },
    Name { value: String },
    /// The address.
    Type { value: String },
    Save,
    /// The server of `address` was asked.
    Checked { address: String, tiles: Option<Tiles>, wrong: Option<Wrong> },
    Discard,
    Sure,
    Close,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Check {
    #[default]
    Ready,
    Busy,
    Wrong(Wrong),
}

/// What the user types.
#[derive(Default, Deserialize)]
#[serde(default)]
pub struct Form {
    /// Empty for a new layer.
    id: String,
    name: String,
    address: String,
    check: Check,
    /// The app asks whether to delete it.
    doomed: bool,
}

impl Form {
    /// The form lies over what the screen shows otherwise.
    pub fn show(&self, view: &mut Value) {
        if self.doomed {
            view["sheet"] = "sure".into();
            view["sure"] = json!({"kind": "layer", "name": self.name, "n": 1});
            return;
        }
        view["sheet"] = "add-layer".into();
        view["new"] = json!({
            "key": if self.id.is_empty() { "add" } else { "change" },
            "name": self.name,
            "address": self.address,
            "hint": match self.check {
                Check::Ready => "ready".into(),
                Check::Busy => "busy".into(),
                Check::Wrong(why) => json!(why),
            },
            "ready": !self.address.trim().is_empty() && self.check != Check::Busy,
            "old": !self.id.is_empty(),
        });
    }
}

/// The layers for a list; `on` is for the map only.
pub fn rows(own: &[OwnLayer], on: Option<&dyn Fn(&str) -> bool>) -> Value {
    let row = |l: &OwnLayer| {
        let mut row = json!({"id": l.id, "name": l.name, "state": "online"});
        if let Some(on) = on {
            row["on"] = on(&l.id).into();
        }
        row
    };
    own.iter().map(row).collect()
}

/// The form of one screen.
pub struct Editor {
    pub layers: Arc<OwnLayers>,
    areas: Arc<Areas>,
    pub form: Option<Form>,
}

impl Editor {
    pub fn new(layers: Arc<OwnLayers>, areas: Arc<Areas>) -> Self {
        Self { layers, areas, form: None }
    }

    /// Takes an event if it is for the form: all that opens it, and whatever it knows while it is open.
    pub fn handle(&mut self, event: &Value, effects: &mut Vec<Value>) -> Option<Option<Work>> {
        let event = Event::deserialize(event).ok()?;
        match &event {
            Event::LayerAdd => self.form = Some(Form::default()),
            Event::Edit { id } => {
                let layer = self.layers.list().into_iter().find(|l| l.id == *id);
                self.form = layer.map(|l| Form { id: l.id, name: l.name, address: l.address, ..Form::default() });
            }
            Event::Checked { .. } if self.form.is_none() => {} // the user gave up
            _ if self.form.is_none() => return None,
            _ => {}
        }
        Some(self.act(event, effects))
    }

    fn act(&mut self, event: Event, effects: &mut Vec<Value>) -> Option<Work> {
        let form = self.form.as_mut()?;
        match event {
            Event::Name { value } => form.name = value,
            Event::Type { value } => (form.address, form.check) = (value, Check::Ready),
            Event::Save if form.check != Check::Busy => match read(&form.address) {
                Err(why) => form.check = Check::Wrong(why),
                Ok(Address::Done(tiles)) => self.keep(tiles, effects),
                Ok(Address::Ask(url)) => {
                    form.check = Check::Busy;
                    let (areas, address) = (Arc::clone(&self.areas), form.address.clone());
                    return Some(Box::new(move || {
                        let tiles = ask(areas.planner(), &url);
                        json!({"name": "checked", "address": address, "tiles": tiles.as_ref().ok(), "wrong": tiles.as_ref().err()})
                    }));
                }
            },
            // Else the user typed on.
            Event::Checked { address, tiles, wrong } if form.check == Check::Busy && form.address == address => match tiles {
                Some(tiles) => self.keep(tiles, effects),
                None => form.check = Check::Wrong(wrong.unwrap_or(Wrong::Answer)),
            },
            Event::Discard => form.doomed = true,
            Event::Sure => match self.layers.delete(&form.id) {
                Ok(()) => self.done(effects),
                Err(_) => (form.doomed, form.check) = (false, Check::Wrong(Wrong::Unsaved)),
            },
            Event::Close if form.doomed => form.doomed = false,
            Event::Close => self.form = None,
            _ => {}
        }
        None
    }

    fn keep(&mut self, tiles: Tiles, effects: &mut Vec<Value>) {
        let Some(form) = &mut self.form else { return };
        let name = if form.name.trim().is_empty() { called(&form.address) } else { form.name.trim().into() };
        let layer = OwnLayer { id: form.id.clone(), name, address: form.address.trim().into(), tiles };
        match self.layers.put(layer) {
            Ok(()) => self.done(effects),
            Err(_) => form.check = Check::Wrong(Wrong::Unsaved),
        }
    }

    fn done(&mut self, effects: &mut Vec<Value>) {
        self.form = None;
        effects.push(json!({"do": "look"}));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::areas::{ByteRange, Fetch, Fetched};
    use crate::Res;
    use pmtiles_sync::{write_archive, Compression, TileType, WriterOptions};

    /// A server with one PMTiles file.
    struct Net(Vec<u8>);
    impl Fetch for Net {
        fn fetch(&self, r: &ByteRange) -> Res<Fetched> {
            if r.url != "https://example.org/ski.pmtiles" {
                return Ok(Fetched::Absent);
            }
            let end = self.0.len().min((r.offset + r.length) as usize);
            Ok(Fetched::Part { bytes: self.0[r.offset as usize..end].to_vec(), etag: None })
        }
    }

    fn editor(name: &str) -> (Editor, std::path::PathBuf) {
        let folder = std::env::temp_dir().join(format!("own-layers-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&folder);
        let metadata = r#"{"vector_layers":[{"id":"runs"},{"id":"lifts"}]}"#.into();
        let options = WriterOptions { tile_type: TileType::Mvt, tile_compression: Compression::Gzip, metadata, ..Default::default() };
        let mut file = Vec::new();
        write_archive(&mut file, vec![((0, 0, 0), b"tile".to_vec())], &options).unwrap();
        let areas = Arc::new(Areas::open(&folder, r#"{"layers":[]}"#, Arc::new(Net(file))).unwrap());
        (Editor::new(Arc::new(OwnLayers::open(&folder)), areas), folder)
    }

    /// Sends events, and what their work gives, and returns the form as the screen shows it.
    fn send(e: &mut Editor, events: &[Value]) -> Value {
        for event in events {
            let mut effects = Vec::new();
            if let Some(work) = e.handle(event, &mut effects).flatten() {
                let mut view = json!({});
                e.form.as_ref().unwrap().show(&mut view);
                assert_eq!((&view["new"]["hint"], &view["new"]["ready"]), (&json!("busy"), &json!(false)));
                e.handle(&work(), &mut effects);
            }
        }
        let mut view = json!({});
        e.form.iter().for_each(|f| f.show(&mut view));
        view
    }

    fn typed(address: &str) -> [Value; 2] {
        [json!({"name": "type", "value": address}), json!({"name": "save"})]
    }

    #[test]
    fn layers_are_added_changed_and_deleted() {
        let (mut e, folder) = editor("all");
        assert!(e.handle(&json!({"name": "save"}), &mut Vec::new()).is_none(), "not for a closed form");
        send(&mut e, &[json!({"name": "layer_add"})]);
        assert_eq!(send(&mut e, &typed("nothing"))["new"]["hint"], "address");
        assert_eq!(send(&mut e, &typed("https://example.org/other.pmtiles"))["new"]["hint"], "answer");
        assert_eq!(send(&mut e, &typed("example.org/ski.pmtiles")), json!({}));
        let first = e.layers.list()[0].clone();
        assert_eq!((&*first.name, &first.tiles), ("example.org", &Tiles::Vector { url: "https://example.org/ski.pmtiles".into(), names: vec!["runs".into(), "lifts".into()] }));

        send(&mut e, &[json!({"name": "edit", "id": first.id}), json!({"name": "name", "value": " Topo "})]);
        send(&mut e, &typed("https://example.org/{z}/{x}/{y}.png"));
        let again = OwnLayers::open(&folder).list();
        assert_eq!((again.len(), &again[0].id, &*again[0].name), (1, &first.id, "Topo"));

        let asked = send(&mut e, &[json!({"name": "edit", "id": first.id}), json!({"name": "discard"})]);
        assert_eq!((&asked["sheet"], &asked["sure"]["name"]), (&json!("sure"), &json!("Topo")));
        assert_eq!(send(&mut e, &[json!({"name": "close"})])["new"]["old"], true, "back to the form");
        send(&mut e, &[json!({"name": "discard"}), json!({"name": "sure"})]);
        assert!(OwnLayers::open(&folder).list().is_empty());
        std::fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn an_answer_that_comes_too_late_changes_nothing() {
        let (mut e, folder) = editor("late");
        send(&mut e, &[json!({"name": "layer_add"}), json!({"name": "type", "value": "example.org/ski.pmtiles"})]);
        let work = e.handle(&json!({"name": "save"}), &mut Vec::new()).flatten().unwrap();
        send(&mut e, &[json!({"name": "type", "value": "example.org/skis"}), work()]);
        assert!(e.form.is_some() && e.layers.list().is_empty());
        std::fs::remove_dir_all(folder).unwrap();
    }
}
