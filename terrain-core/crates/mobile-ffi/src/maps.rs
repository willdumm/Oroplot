//! The user's named maps for Swift and Kotlin: `app_core::maps`.

use crate::{failed, EngineError};
use app_core::maps;
use std::sync::Arc;

/// All named maps, for the screens about them.
#[derive(uniffi::Object)]
pub struct Maps {
    pub(crate) maps: Arc<maps::Maps>,
}

#[uniffi::export]
impl Maps {
    /// The maps stay in `folder`, which belongs in the phone's backup.
    #[uniffi::constructor]
    pub fn new(folder: String) -> Result<Self, EngineError> {
        Ok(Self { maps: Arc::new(maps::Maps::open(folder.as_ref()).map_err(failed)?) })
    }
}
