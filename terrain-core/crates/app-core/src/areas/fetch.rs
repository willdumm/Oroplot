//! How the host fetches small parts of online files.

use super::ByteRange;
use crate::Res;
use std::sync::atomic::{AtomicUsize, Ordering};

pub enum Fetched {
    /// `etag` is the version the server names.
    Part { bytes: Vec<u8>, etag: Option<String> },
    /// The server has no such file.
    Absent,
}

/// Blocks until the answer is there. Called from several threads at once.
pub trait Fetch: Send + Sync {
    fn fetch(&self, range: &ByteRange) -> Res<Fetched>;
}

/// Runs `f` on all items, eight at a time, until one fails.
pub fn side_by_side<T: Sync>(items: &[T], f: impl Fn(&T) -> Res<()> + Sync) -> Res<()> {
    let next = AtomicUsize::new(0);
    let work = || std::iter::from_fn(|| items.get(next.fetch_add(1, Ordering::Relaxed))).try_for_each(&f);
    if items.len() < 2 {
        return work();
    }
    std::thread::scope(|s| {
        let threads: Vec<_> = (0..items.len().min(8)).map(|_| s.spawn(work)).collect();
        threads.into_iter().try_for_each(|t| t.join().expect("a fetch crashed"))
    })
}
