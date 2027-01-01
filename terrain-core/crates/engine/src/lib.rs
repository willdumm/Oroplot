//! The engine behind the web page and the phone apps, free of any platform. `monoplot-wasm` wraps
//! it for the browser, `mobile-ffi` for Swift and Kotlin.
//!
//! It is synchronous but tiles arrive asynchronously. [`Core::run`] therefore works as a
//! miss-and-retry loop with the host: a run records the tiles it lacked ([`Core::take_wanted`]);
//! the host fetches them, passes them to [`Core::add_tile`] and reruns, until nothing is wanted.
//! The operations and their JSON are described in `web/PROTOCOL.md`.

mod clip;
#[cfg(feature = "files")]
pub mod folder;
mod lens;
mod ops;
pub mod oriented_photo;
mod pair;
mod photo;
#[cfg(feature = "files")]
pub mod photo_file;
mod placing;
mod shots;
mod store;
mod verdict;

pub use clip::Clip;
pub use lens::LensJson;
pub use ops::{calc, detect, CameraJson, Core, SourceConfig};
pub use pair::Pair;
pub use store::{StoreSource, TilePool, TileStore};

#[cfg(test)]
mod tests;
