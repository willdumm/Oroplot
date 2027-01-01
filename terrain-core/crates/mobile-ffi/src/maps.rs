//! The user's named maps and own layers for Swift and Kotlin: `app_core::maps` and `app_core::layers`.

use crate::{failed, EngineError};
use app_core::{layers, maps};
use std::sync::Arc;

/// All named maps, for the screens about them.
#[derive(uniffi::Object)]
pub struct Maps {
    pub(crate) maps: Arc<maps::Maps>,
    pub(crate) layers: Arc<layers::OwnLayers>,
}

#[uniffi::export]
impl Maps {
    /// The maps stay in `folder`, which belongs in the phone's backup.
    #[uniffi::constructor]
    pub fn new(folder: String) -> Result<Self, EngineError> {
        let maps = Arc::new(maps::Maps::open(folder.as_ref()).map_err(failed)?);
        Ok(Self { maps, layers: Arc::new(layers::OwnLayers::open(folder.as_ref())) })
    }
}
