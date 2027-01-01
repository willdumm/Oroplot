//! Cuts an archive out of others without reading them whole: first which bytes to fetch and where
//! they go, then the host fetches them in any order.

use std::ops::Range;

use crate::writer::Layout;
use crate::{Error, WriterOptions};

/// A tile of the new archive, and where its stored bytes are now.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Stored {
    pub id: u64,
    /// Which of the host's archives has it.
    pub source: usize,
    pub at: Range<u64>,
}

/// Part of a fetched range, and its place in the new archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Piece {
    /// From the start of the range.
    pub from: u64,
    pub length: u64,
    pub to: u64,
}

/// One range to fetch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Fetch {
    pub source: usize,
    pub range: Range<u64>,
    pub pieces: Vec<Piece>,
}

/// A new archive: `head` at its start, then the pieces of all `fetches`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cut {
    pub head: Vec<u8>,
    pub length: u64,
    pub fetches: Vec<Fetch>,
}

/// Plans an archive of `tiles`, which are copied as they are stored. So `opts.tile_compression` must
/// say how that is. Ranges close together are joined, smallest gaps first, until `extra` times the
/// needed bytes are read in vain; no range with more than one tile gets longer than `longest`.
pub fn cut(mut tiles: Vec<Stored>, opts: &WriterOptions, extra: f64, longest: u64) -> Result<Cut, Error> {
    tiles.sort_unstable_by_key(|t| t.id);
    let content = |t: &Stored| (t.source, t.at.start);
    let layout = Layout::new(tiles.iter().map(|t| (t.id, content(t), (t.at.end - t.at.start) as usize)))?;
    let head = layout.head(opts)?;

    let mut to = head.len() as u64;
    let mut parts = Vec::with_capacity(layout.stored.len());
    for &i in &layout.stored {
        parts.push((&tiles[i], to));
        to += tiles[i].at.end - tiles[i].at.start;
    }
    parts.sort_unstable_by_key(|(t, _)| content(t));
    let gap = |a: &Stored, b: &Stored| (a.source == b.source).then(|| b.at.start.checked_sub(a.at.end)).flatten();

    // The widest gap that still fits into the allowance.
    let mut gaps: Vec<u64> = parts.windows(2).filter_map(|w| gap(w[0].0, w[1].0)).collect();
    gaps.sort_unstable();
    let allowed = layout.data_length as f64 * extra;
    let mut read = 0;
    let widest = gaps.into_iter().take_while(|g| {
        read += g;
        read as f64 <= allowed
    });
    let widest = widest.last();

    let mut fetches: Vec<Fetch> = Vec::new();
    let mut last: Option<&Stored> = None;
    for (t, to) in parts {
        let near = last.and_then(|l| gap(l, t)).is_some_and(|g| Some(g) <= widest);
        match fetches.last_mut() {
            Some(f) if near && t.at.end - f.range.start <= longest => f.range.end = t.at.end,
            _ => fetches.push(Fetch { source: t.source, range: t.at.clone(), pieces: Vec::new() }),
        }
        let f = fetches.last_mut().expect("just added");
        let (from, length) = (t.at.start - f.range.start, t.at.end - t.at.start);
        match f.pieces.last_mut() {
            Some(p) if p.from + p.length == from && p.to + p.length == to => p.length += length,
            _ => f.pieces.push(Piece { from, length, to }),
        }
        last = Some(t);
    }
    Ok(Cut { length: to, head, fetches })
}
