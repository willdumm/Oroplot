//! Saved areas and the screens about them for Swift and Kotlin: `app_core::areas` and `app_core::screens`.

use crate::{failed, EngineError, Maps};
use app_core::{areas, screens};
use std::sync::{Arc, Mutex};

/// The host's answer to a request for a part of a file.
#[derive(uniffi::Record)]
pub struct Reply {
    /// HTTP status, 0 if there was no answer.
    pub status: u16,
    pub etag: Option<String>,
    pub bytes: Vec<u8>,
}

/// Fetches a small part of an online file, and waits for it. Called from several threads at once, never the main one.
#[uniffi::export(with_foreign)]
pub trait Fetcher: Send + Sync {
    fn fetch(&self, url: String, offset: u64, length: u64) -> Reply;
    /// For the log of the phone: a tile that the map asked for and didn't get, and why.
    fn missed(&self, what: String);
}

struct Net(Arc<dyn Fetcher>);

impl areas::Fetch for Net {
    fn fetch(&self, r: &areas::ByteRange) -> Result<areas::Fetched, String> {
        let Reply { status, etag, bytes } = self.0.fetch(r.url.clone(), r.offset, r.length);
        match status {
            206 => Ok(areas::Fetched::Part { bytes, etag }),
            404 => Ok(areas::Fetched::Absent),
            _ => Err(format!("{}: status {status}", r.url)),
        }
    }
}

#[derive(uniffi::Enum)]
pub enum Signal {
    Wifi,
    Mobile,
    None,
}

/// A part of a download to fetch into a file, for [`Areas::take`].
#[derive(uniffi::Record)]
pub struct DuePart {
    pub key: String,
    pub url: String,
    pub offset: u64,
    pub length: u64,
    pub mobile: bool,
}

/// All saved areas and downloads: [`areas::Areas`]. Opening and taking parts may take a while.
#[derive(uniffi::Object)]
pub struct Areas {
    pub(crate) areas: Arc<areas::Areas>,
    pub(crate) fetcher: Arc<dyn Fetcher>,
}

#[uniffi::export]
impl Areas {
    /// `layers` is the text of `app/map/layers.json`.
    #[uniffi::constructor]
    pub fn new(folder: String, layers: String, fetcher: Arc<dyn Fetcher>) -> Result<Self, EngineError> {
        let net = Arc::new(Net(Arc::clone(&fetcher)));
        Ok(Self { areas: Arc::new(areas::Areas::open(folder.as_ref(), &layers, net).map_err(failed)?), fetcher })
    }

    /// Call at the start and when one of these changes; `today` is `2027-01-01`.
    pub fn set_phone(&self, network: Signal, free: u64, today: String) {
        let network = match network {
            Signal::Wifi => areas::Network::Wifi,
            Signal::Mobile => areas::Network::Mobile,
            Signal::None => areas::Network::None,
        };
        self.areas.set_phone(areas::Phone { network, free, today });
    }

    /// What should be on its way now: start what is missing, cancel the rest.
    pub fn due(&self) -> Vec<DuePart> {
        let part = |areas::Due { key, range: r, mobile }| DuePart { key, url: r.url, offset: r.offset, length: r.length, mobile };
        self.areas.due().into_iter().map(part).collect()
    }

    /// Takes the answer to a part. True when its area is finished, so that the map must be drawn again.
    pub fn take(&self, key: String, status: u16, etag: Option<String>, file: String) -> bool {
        self.areas.take(&key, status, etag.as_deref(), file.as_ref())
    }

    /// The logic of the map.
    pub fn map_screen(&self, maps: Arc<Maps>) -> Arc<Screen> {
        Screen::of(screens::MapScreen::new(Arc::clone(&self.areas), Arc::clone(&maps.maps), Arc::clone(&maps.layers)))
    }

    /// The logic of the settings screen.
    pub fn settings_screen(&self, maps: Arc<Maps>) -> Arc<Screen> {
        Screen::of(screens::Settings::new(Arc::clone(&self.areas), Arc::clone(&maps.layers)))
    }

    /// The logic for choosing a new area, or for changing the one with this `id`.
    pub fn area_screen(&self, id: Option<String>) -> Arc<Screen> {
        Screen::of(screens::AreaScreen::new(Arc::clone(&self.areas), id.as_deref()))
    }
}

/// See [`screens::Step`]; `view` and `effects` are JSON.
#[derive(uniffi::Record)]
pub struct Step {
    pub view: String,
    pub effects: String,
    pub work: Option<Arc<Work>>,
}

/// Slow work of a screen, to run once and off the main thread. Gives the event to send to the screen afterwards.
#[derive(uniffi::Object)]
pub struct Work {
    work: Mutex<Option<screens::Work>>,
}

#[uniffi::export]
impl Work {
    pub fn run(&self) -> String {
        let work = self.work.lock().unwrap().take();
        work.map_or(String::new(), |w| w().to_string())
    }
}

/// The logic of one screen: events in, what it shows out.
#[derive(uniffi::Object)]
pub struct Screen {
    screen: Mutex<Box<dyn screens::Screen>>,
}

impl Screen {
    fn of(screen: impl screens::Screen + 'static) -> Arc<Self> {
        Arc::new(Self { screen: Mutex::new(Box::new(screen)) })
    }
}

#[uniffi::export]
impl Screen {
    /// `event` is JSON with a `name`. What the screen doesn't know changes nothing.
    pub fn handle(&self, event: String) -> Step {
        let event = serde_json::from_str(&event).unwrap_or_default();
        let screens::Step { view, effects, work } = self.screen.lock().unwrap().handle(&event);
        let work = work.map(|w| Arc::new(Work { work: Mutex::new(Some(w)) }));
        Step { view: view.to_string(), effects: serde_json::Value::from(effects).to_string(), work }
    }
}
