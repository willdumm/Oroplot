//! Timing for progress reports. `std::time::Instant` panics on wasm32-unknown-unknown, where
//! every duration here is 0.

#[derive(Clone, Copy)]
pub struct Instant(#[cfg(not(target_arch = "wasm32"))] std::time::Instant);

impl Instant {
    pub fn now() -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        return Self(std::time::Instant::now());
        #[cfg(target_arch = "wasm32")]
        Self()
    }

    pub fn elapsed(&self) -> std::time::Duration {
        #[cfg(not(target_arch = "wasm32"))]
        return self.0.elapsed();
        #[cfg(target_arch = "wasm32")]
        std::time::Duration::ZERO
    }
}
