//! What the phone apps share beyond the engine. The host does the fetching, drawing and sensing;
//! what to fetch, what it means and how it is kept is decided here (`app/docs/native-boundary.md`).

pub mod areas;
pub mod layers;
pub mod maps;
mod names;
pub mod screens;

pub(crate) type Res<T> = Result<T, String>;
