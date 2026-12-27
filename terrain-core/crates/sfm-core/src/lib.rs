//! Structure from motion for short video clips, without file I/O: feature tracks
//! ([`track`]), bundle adjustment ([`ba`]). Loops run in the ambient rayon pool with the
//! `parallel` feature and serially without it.

pub mod ba;
pub mod clock;
pub mod grid;
mod par;
pub mod register;
pub mod sky;
pub mod track;

pub type Res<T> = Result<T, Box<dyn std::error::Error>>;

/// Receives one-line progress messages.
pub type Log<'a> = &'a (dyn Fn(&str) + Sync);

/// Formats a line and sends it to a [`Log`].
macro_rules! say {
    ($log:expr, $($x:tt)*) => { $log(&format!($($x)*)) };
}
pub(crate) use say;
