//! Random-access byte sources.

use std::collections::{BTreeMap, BTreeSet};
use std::io;
use std::ops::Range;
use std::sync::{Arc, Mutex, RwLock};

/// Random-access byte source, safe to share between threads.
pub trait ReadAt: Send + Sync {
    /// Fills `buf` with the bytes starting at `offset`, or fails with
    /// `UnexpectedEof` if the source is too short.
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()>;
}

fn read_slice(data: &[u8], offset: u64, buf: &mut [u8]) -> io::Result<()> {
    let start = usize::try_from(offset).ok();
    let src = start
        .and_then(|s| s.checked_add(buf.len()).map(|e| (s, e)))
        .and_then(|(s, e)| data.get(s..e));
    match src {
        Some(src) => {
            buf.copy_from_slice(src);
            Ok(())
        }
        None => Err(io::ErrorKind::UnexpectedEof.into()),
    }
}

impl ReadAt for std::fs::File {
    #[cfg(unix)]
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        std::os::unix::fs::FileExt::read_exact_at(self, buf, offset)
    }

    #[cfg(windows)]
    fn read_exact_at(&self, mut offset: u64, mut buf: &mut [u8]) -> io::Result<()> {
        use std::os::windows::fs::FileExt;
        while !buf.is_empty() {
            match self.seek_read(buf, offset) {
                Ok(0) => return Err(io::ErrorKind::UnexpectedEof.into()),
                Ok(n) => {
                    buf = &mut buf[n..];
                    offset += n as u64;
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    /// Targets without positional file reads (e.g. wasm32-unknown-unknown).
    #[cfg(not(any(unix, windows)))]
    fn read_exact_at(&self, _offset: u64, _buf: &mut [u8]) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

impl ReadAt for Vec<u8> {
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        read_slice(self, offset, buf)
    }
}

impl ReadAt for std::sync::Arc<[u8]> {
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        read_slice(self, offset, buf)
    }
}

/// Adapter making any `AsRef<[u8]>` buffer (e.g. a memory map) a [`ReadAt`].
#[derive(Debug, Clone)]
pub struct MemSource<T>(pub T);

impl<T: AsRef<[u8]> + Send + Sync> ReadAt for MemSource<T> {
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        read_slice(self.0.as_ref(), offset, buf)
    }
}

/// Parts of a large remote file. Reading what isn't there fails with `WouldBlock` and is remembered,
/// so the host can fetch it and ask again.
#[derive(Debug, Default)]
pub struct Sparse {
    parts: RwLock<BTreeMap<u64, Vec<u8>>>,
    missed: Mutex<BTreeSet<(u64, u64)>>,
}

impl Sparse {
    /// Adds the bytes that start at `offset`.
    pub fn add(&self, offset: u64, bytes: Vec<u8>) {
        self.parts.write().unwrap().insert(offset, bytes);
    }

    /// What was asked for and not there, since the last call.
    pub fn take_missed(&self) -> Vec<Range<u64>> {
        let missed = std::mem::take(&mut *self.missed.lock().unwrap());
        missed.into_iter().map(|(a, b)| a..b).collect()
    }
}

impl ReadAt for Sparse {
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        let parts = self.parts.read().unwrap();
        let found = parts.range(..=offset).next_back();
        if let Some((start, bytes)) = found {
            if read_slice(bytes, offset - start, buf).is_ok() {
                return Ok(());
            }
        }
        self.missed.lock().unwrap().insert((offset, offset.saturating_add(buf.len() as u64)));
        Err(io::ErrorKind::WouldBlock.into())
    }
}

impl<T: ReadAt + ?Sized> ReadAt for Arc<T> {
    fn read_exact_at(&self, offset: u64, buf: &mut [u8]) -> io::Result<()> {
        (**self).read_exact_at(offset, buf)
    }
}
