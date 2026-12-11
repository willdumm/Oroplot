//! Photo skyline extraction (stage C of the monoplotting engine).
//!
//! Produces a per-column skyline curve (`Skyline`) either from a sky-probability mask
//! ([`skyline_from_mask`], preferred) or from a raw RGB image with a heuristic detector
//! ([`detect_skyline`]). Columns where the skyline is unknown come back as `None`.

#![allow(clippy::needless_range_loop)]

mod detect;
mod mask;
mod skyline;

pub use detect::{detect_skyline, detect_skyline_hinted, detect_skyline_in_band, DetectOptions};
pub use mask::{skyline_from_mask, MaskOptions};
pub use skyline::{Skyline, DIFFUSE_SPREAD, MAX_DIFFUSE_SHARE};

/// Row-major sky-probability mask (0 = not sky, 255 = sky).
#[derive(Clone, Copy, Debug)]
pub struct MaskRef<'a> {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// `width * height` probabilities.
    pub data: &'a [u8],
}

/// Channel layout of an [`ImageRef`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PixelFormat {
    /// 3 bytes per pixel.
    Rgb8,
    /// 4 bytes per pixel (alpha ignored).
    Rgba8,
}

impl PixelFormat {
    pub(crate) fn bytes(self) -> usize {
        match self {
            PixelFormat::Rgb8 => 3,
            PixelFormat::Rgba8 => 4,
        }
    }
}

/// Row-major sRGB image.
#[derive(Clone, Copy, Debug)]
pub struct ImageRef<'a> {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Channel layout.
    pub format: PixelFormat,
    /// Pixel bytes.
    pub data: &'a [u8],
}

#[cfg(test)]
mod tests;
