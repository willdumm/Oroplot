//! What the screens do and show (`app/docs/plan.md`, section 4.1). Each screen takes events and answers with the data its
//! layout (`app/ui/screens/`) is filled from. No texts here: the view names them, `app/ui/strings/` has them.

mod area;
mod layers;
mod map;
#[cfg(test)]
mod scenarios;
mod settings;

pub use area::AreaScreen;
pub use map::MapScreen;
pub use settings::Settings;

use serde::Deserialize;
use serde_json::{json, Value};

/// Something slow. The host runs it off the main thread and hands what it returns to the screen, as an event.
pub type Work = Box<dyn FnOnce() -> Value + Send>;

pub struct Step {
    /// `/view` of the layout.
    pub view: Value,
    /// What the host has to do, each `{"do": …}`:
    ///
    /// | | |
    /// |---|---|
    /// | `open` | show the screen `screen`, about `id` if there is one |
    /// | `leave` | go back, or to the tab `to` |
    /// | `fetch` | compare the running requests with [`crate::areas::Areas::due`] |
    /// | `map` | the saved areas changed: draw the map again |
    /// | `look` | send `look` to all screens: something that several show has changed |
    /// | `keep` | keep `state` over restarts, for the next `begin` of `screen` |
    /// | `ask_position` | ask the user to let the app know the position |
    /// | `phone_settings` | show the app's page in the phone's settings |
    /// | `name` | ask for a name, at first `name`, and send it as `renamed`; an empty `id` is for something new |
    /// | `pick` | let the user choose a file to import, and send its `path` and name (`called`) as `file` |
    /// | `give` | offer the file `path` to other apps and phones, and send `given` at the end, with `went` if it did |
    /// | `fit` | move the map so that it shows what is between the two `corners` |
    /// | `record` | send every position as `fix`, also in the background, or stop that if `on` is false |
    /// | `trail` | draw the recorded line: `all` its parts, or `add` a point to the last one |
    pub effects: Vec<Value>,
    pub work: Option<Work>,
}

impl Step {
    fn new(view: Value) -> Self {
        Self { view, effects: Vec::new(), work: None }
    }
}

pub trait Screen: Send {
    /// `event` has a `name` and what belongs to it, from the layout or from the host. All screens know `look`, for the
    /// start and for changes elsewhere: the phone, a download. A screen ignores what it doesn't know.
    fn handle(&mut self, event: &Value) -> Step;
}

fn notice(key: &str, tone: &str, bytes: Option<u64>) -> Value {
    json!({"key": key, "tone": tone, "bytes": bytes})
}

/// The layers of an area in one word.
fn with<'a>(layers: impl Iterator<Item = &'a str>) -> &'static str {
    let (mut map, mut terrain) = (false, false);
    for l in layers {
        map |= l == "map";
        terrain |= l == "terrain";
    }
    match (map, terrain) {
        (true, true) => "basic",
        (true, false) => "map",
        (false, true) => "terrain",
        (false, false) => "none",
    }
}

/// What is drawn by hand, with every step for undo. The last one counts.
#[derive(Deserialize)]
#[serde(from = "Vec<T>")]
struct Steps<T> {
    all: Vec<T>,
    /// The last step is a drag that goes on.
    dragging: bool,
}

impl<T> From<Vec<T>> for Steps<T> {
    fn from(all: Vec<T>) -> Self {
        Self { all, dragging: false }
    }
}

impl<T> Default for Steps<T> {
    fn default() -> Self {
        Vec::new().into()
    }
}

impl<T: Clone + Default> Steps<T> {
    fn now(&self) -> T {
        self.all.last().cloned().unwrap_or_default()
    }

    fn is_empty(&self) -> bool {
        self.all.is_empty()
    }

    fn push(&mut self, step: T) {
        self.all.push(step);
        self.dragging = false;
    }

    /// However long a drag is, it is one step.
    fn drag(&mut self, step: T, moving: bool) {
        if std::mem::replace(&mut self.dragging, moving) {
            self.all.pop();
        }
        self.all.push(step);
    }

    fn undo(&mut self) {
        self.all.pop();
        self.dragging = false;
    }
}
