//! Saved areas for Swift and Kotlin: `app_core::areas`, with JSON for shapes and areas.

use crate::{failed, EngineError};
use app_core::areas;
use std::sync::{Arc, Mutex};

/// A part of an online file to fetch. Answers must have the version `etag`, if it is set.
#[derive(uniffi::Record)]
pub struct WantedRange {
    pub id: u32,
    pub url: String,
    pub etag: Option<String>,
    pub offset: u64,
    pub length: u64,
}

fn wanted((id, r): (usize, areas::ByteRange)) -> WantedRange {
    WantedRange { id: id as u32, url: r.url, etag: r.etag, offset: r.offset, length: r.length }
}

/// Either the survey, or what to fetch for it before asking again.
#[derive(uniffi::Record)]
pub struct AreaAnswer {
    pub survey: Option<Arc<AreaSurvey>>,
    pub need: Vec<WantedRange>,
}

/// See [`areas::Planner`]. Calls may take a while; keep them off the main thread.
#[derive(uniffi::Object)]
pub struct AreaPlanner {
    planner: areas::Planner,
}

#[uniffi::export]
impl AreaPlanner {
    /// `layers` is the text of `app/map/layers.json`.
    #[uniffi::constructor]
    pub fn new(layers: String) -> Result<Self, EngineError> {
        Ok(Self { planner: areas::Planner::new(&layers).map_err(failed)? })
    }

    pub fn survey(&self, shape_json: String) -> Result<AreaAnswer, EngineError> {
        let shape = serde_json::from_str(&shape_json).map_err(failed)?;
        Ok(match self.planner.survey(&shape).map_err(failed)? {
            areas::Answer::Ready(survey) => AreaAnswer { survey: Some(Arc::new(AreaSurvey { survey })), need: vec![] },
            areas::Answer::Need(need) => AreaAnswer { survey: None, need: need.into_iter().enumerate().map(wanted).collect() },
        })
    }

    /// The answer to a part of `need`, with the version the server named.
    pub fn give(&self, to: WantedRange, bytes: Vec<u8>, etag: Option<String>) -> Result<(), EngineError> {
        let WantedRange { url, etag: known, offset, length, .. } = to;
        self.planner.give(&areas::ByteRange { url, etag: known, offset, length }, bytes, etag).map_err(failed)
    }

    /// The server has no such file (404).
    pub fn absent(&self, url: String) {
        self.planner.absent(&url);
    }
}

/// What the user wants to have.
#[derive(uniffi::Record)]
pub struct AreaChoice {
    pub id: String,
    pub name: String,
    pub level: String,
    pub layers: Vec<String>,
    /// Today, `2027-01-01`.
    pub saved: String,
}

/// See [`areas::Survey`].
#[derive(uniffi::Object)]
pub struct AreaSurvey {
    survey: areas::Survey,
}

#[uniffi::export]
impl AreaSurvey {
    /// Size of one layer at a level of detail.
    pub fn bytes(&self, layer: String, level: String) -> u64 {
        self.survey.bytes(&layer, &level)
    }

    /// Starts the download into `folder`, in place of an unfinished one.
    pub fn download(&self, folder: String, choice: AreaChoice) -> Result<Arc<AreaDownload>, EngineError> {
        let AreaChoice { id, name, level, layers, saved } = choice;
        let job = self.survey.job(areas::Choice { id, name, level, layers, saved }).map_err(failed)?;
        Ok(AreaDownload::of(areas::Download::start(folder.as_ref(), job).map_err(failed)?))
    }
}

#[derive(uniffi::Record)]
pub struct AreaProgress {
    pub got: u64,
    pub of: u64,
}

/// See [`areas::Download`]. Nothing can be done with it after `finish` or `cancel`.
#[derive(uniffi::Object)]
pub struct AreaDownload {
    download: Mutex<Option<Arc<areas::Download>>>,
}

impl AreaDownload {
    fn of(download: areas::Download) -> Arc<Self> {
        Arc::new(Self { download: Mutex::new(Some(Arc::new(download))) })
    }

    fn get(&self) -> Result<Arc<areas::Download>, EngineError> {
        self.download.lock().unwrap().clone().ok_or_else(|| failed("this download is over"))
    }

    fn take(&self) -> Result<areas::Download, EngineError> {
        let mut slot = self.download.lock().unwrap();
        let download = slot.take().ok_or_else(|| failed("this download is over"))?;
        Arc::try_unwrap(download).map_err(|d| {
            *slot = Some(d);
            failed("a part is still being written")
        })
    }
}

#[uniffi::export]
impl AreaDownload {
    pub fn wants(&self) -> Result<Vec<WantedRange>, EngineError> {
        Ok(self.get()?.wants().into_iter().map(wanted).collect())
    }

    /// Writes the fetched part `id` from `file`, which the system's background download made.
    pub fn give_file(&self, id: u32, file: String) -> Result<(), EngineError> {
        let bytes = std::fs::read(&file).map_err(|e| failed(format!("{file}: {e}")))?;
        self.get()?.give(id as usize, &bytes).map_err(failed)
    }

    pub fn progress(&self) -> Result<AreaProgress, EngineError> {
        let areas::Progress { got, of } = self.get()?.progress();
        Ok(AreaProgress { got, of })
    }

    /// `area.json` of the finished area.
    pub fn finish(&self) -> Result<String, EngineError> {
        serde_json::to_string(&self.take()?.finish().map_err(failed)?).map_err(failed)
    }

    pub fn cancel(&self) -> Result<(), EngineError> {
        self.take()?.cancel().map_err(failed)
    }
}

/// The unfinished download for `folder`, if there is one. Call it for every area at the start of the app.
#[uniffi::export]
pub fn resume_area(folder: String) -> Result<Option<Arc<AreaDownload>>, EngineError> {
    Ok(areas::Download::resume(folder.as_ref()).map_err(failed)?.map(AreaDownload::of))
}
