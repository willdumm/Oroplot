//! How the host fetches small parts of online files.

use super::ByteRange;
use crate::Res;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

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

/// For the map: a network that doesn't answer makes it wait once, not for every tile.
///
/// After a request without an answer the others fail at once. Each time `rest` has passed, one request tries again, and
/// its answer lets all through. So a dead signal costs as little as no signal.
pub struct Gate {
    net: Arc<dyn Fetch>,
    rest: Duration,
    state: Mutex<State>,
}

#[derive(Default)]
struct State {
    waiting: usize,
    answered: Option<Instant>,
    failed: Option<Instant>,
}

/// Requests for the map that may wait at once: more than it makes on a good network.
const MOST_WAITING: usize = 64;

impl Gate {
    pub fn new(net: Arc<dyn Fetch>, rest: Duration) -> Self {
        Self { net, rest, state: Mutex::default() }
    }

    /// The network is another one now.
    pub fn open(&self) {
        self.state.lock().unwrap().failed = None;
    }
}

impl Fetch for Gate {
    fn fetch(&self, range: &ByteRange) -> Res<Fetched> {
        let start = Instant::now();
        {
            let mut s = self.state.lock().unwrap();
            let open = match s.failed {
                None => s.waiting < MOST_WAITING,
                Some(t) => s.waiting == 0 && t.elapsed() >= self.rest,
            };
            if !open {
                return Err("the network doesn't answer".into());
            }
            s.waiting += 1;
        }
        let answer = self.net.fetch(range);
        let mut s = self.state.lock().unwrap();
        s.waiting -= 1;
        if answer.is_ok() {
            (s.answered, s.failed) = (Some(Instant::now()), None);
        } else if s.answered.is_none_or(|t| t < start) {
            // Otherwise others were answered meanwhile: the network is only slow.
            s.failed = Some(Instant::now());
        }
        answer
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
    use std::sync::Barrier;

    #[derive(Default)]
    struct Net {
        asked: AtomicUsize,
        works: AtomicBool,
    }
    impl Fetch for Net {
        fn fetch(&self, _: &ByteRange) -> Res<Fetched> {
            self.asked.fetch_add(1, Relaxed);
            self.works.load(Relaxed).then_some(Fetched::Absent).ok_or_else(|| "no answer".into())
        }
    }

    fn part(url: &str) -> ByteRange {
        ByteRange { url: url.into(), etag: None, offset: 0, length: 1 }
    }

    #[test]
    fn a_dead_network_is_asked_once_per_rest() {
        let net = Arc::new(Net::default());
        let ask = |gate: &Gate, n: usize| (0..n).filter(|_| gate.fetch(&part("a")).is_ok()).count();
        let gate = Gate::new(net.clone(), Duration::from_secs(3600));
        assert_eq!((ask(&gate, 9), net.asked.load(Relaxed)), (0, 1));
        net.works.store(true, Relaxed);
        assert_eq!((ask(&gate, 9), net.asked.load(Relaxed)), (0, 1), "still resting");
        gate.open();
        assert_eq!((ask(&gate, 9), net.asked.load(Relaxed)), (9, 10));

        let gate = Gate::new(net.clone(), Duration::ZERO);
        net.works.store(false, Relaxed);
        assert_eq!(ask(&gate, 1), 0);
        net.works.store(true, Relaxed);
        assert_eq!(ask(&gate, 9), 9, "after the rest, one answer opens it");
    }

    /// Fails for `slow`, but only after another request was answered.
    struct Uneven(Barrier, Barrier);
    impl Fetch for Uneven {
        fn fetch(&self, r: &ByteRange) -> Res<Fetched> {
            if r.url != "slow" {
                return Ok(Fetched::Absent);
            }
            self.0.wait();
            self.1.wait();
            Err("no answer".into())
        }
    }

    #[test]
    fn one_lost_request_among_others_changes_nothing() {
        let net = Arc::new(Uneven(Barrier::new(2), Barrier::new(2)));
        let gate = Gate::new(net.clone(), Duration::from_secs(3600));
        std::thread::scope(|s| {
            let slow = s.spawn(|| gate.fetch(&part("slow")).is_ok());
            net.0.wait();
            assert!(gate.fetch(&part("a")).is_ok());
            net.1.wait();
            assert!(!slow.join().unwrap());
        });
        assert!(gate.fetch(&part("a")).is_ok());
    }
}
