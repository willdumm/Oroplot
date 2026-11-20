//! Directory entries and their varint wire encoding.

use crate::{corrupt, Compression, Error};

/// One directory entry. `run_length == 0` marks a leaf-directory pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Entry {
    pub tile_id: u64,
    pub offset: u64,
    pub length: u32,
    pub run_length: u32,
}

/// A decoded directory, sorted by tile ID.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Directory {
    pub entries: Vec<Entry>,
}

pub(crate) fn put_varint(out: &mut Vec<u8>, mut v: u64) {
    while v >= 0x80 {
        out.push(v as u8 | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

pub(crate) fn get_varint(buf: &mut &[u8]) -> Result<u64, Error> {
    let mut v = 0u64;
    for i in 0..10 {
        let &b = buf.get(i).ok_or_else(|| corrupt("truncated varint"))?;
        if i == 9 && b > 1 {
            return Err(corrupt("varint overflow"));
        }
        v |= u64::from(b & 0x7f) << (7 * i);
        if b < 0x80 {
            *buf = &buf[i + 1..];
            return Ok(v);
        }
    }
    Err(corrupt("varint too long"))
}

fn get_u32(buf: &mut &[u8]) -> Result<u32, Error> {
    u32::try_from(get_varint(buf)?).map_err(|_| corrupt("value exceeds u32"))
}

impl Directory {
    /// Decompresses and decodes a serialized directory.
    pub fn decode(compression: Compression, data: Vec<u8>) -> Result<Self, Error> {
        let raw = compression.decompress(data)?;
        let mut buf = raw.as_slice();
        let n = usize::try_from(get_varint(&mut buf)?).map_err(|_| corrupt("entry count"))?;
        // Each entry needs at least four bytes, which bounds the allocation.
        if n > buf.len() {
            return Err(corrupt("entry count exceeds directory size"));
        }
        let mut entries = vec![
            Entry {
                tile_id: 0,
                offset: 0,
                length: 0,
                run_length: 0
            };
            n
        ];
        let mut id = 0u64;
        for e in &mut entries {
            id = id
                .checked_add(get_varint(&mut buf)?)
                .ok_or_else(|| corrupt("tile id overflow"))?;
            e.tile_id = id;
        }
        for e in &mut entries {
            e.run_length = get_u32(&mut buf)?;
        }
        for e in &mut entries {
            e.length = get_u32(&mut buf)?;
        }
        for i in 0..n {
            let v = get_varint(&mut buf)?;
            entries[i].offset = match (v, i) {
                (0, 0) => return Err(corrupt("first entry has implicit offset")),
                (0, _) => {
                    let p = entries[i - 1];
                    p.offset
                        .checked_add(u64::from(p.length))
                        .ok_or_else(|| corrupt("offset overflow"))?
                }
                (v, _) => v - 1,
            };
        }
        Ok(Self { entries })
    }

    /// Serializes and compresses the directory.
    pub fn encode(&self, compression: Compression) -> Result<Vec<u8>, Error> {
        let mut out = Vec::new();
        put_varint(&mut out, self.entries.len() as u64);
        let mut last = 0;
        for e in &self.entries {
            put_varint(&mut out, e.tile_id - last);
            last = e.tile_id;
        }
        for e in &self.entries {
            put_varint(&mut out, e.run_length.into());
        }
        for e in &self.entries {
            put_varint(&mut out, e.length.into());
        }
        for (i, e) in self.entries.iter().enumerate() {
            let contiguous = i > 0 && {
                let p = self.entries[i - 1];
                e.offset == p.offset + u64::from(p.length)
            };
            put_varint(&mut out, if contiguous { 0 } else { e.offset + 1 });
        }
        compression.compress(&out)
    }

    /// Finds the entry with the largest `tile_id <= id`.
    pub fn find(&self, id: u64) -> Option<&Entry> {
        let i = self.entries.partition_point(|e| e.tile_id <= id);
        i.checked_sub(1).map(|i| &self.entries[i])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn varint_round_trip() {
        for v in [
            0u64,
            1,
            127,
            128,
            255,
            16383,
            16384,
            u32::MAX as u64,
            1 << 56,
            u64::MAX - 1,
            u64::MAX,
        ] {
            let mut out = Vec::new();
            put_varint(&mut out, v);
            let mut s = out.as_slice();
            assert_eq!(get_varint(&mut s).unwrap(), v);
            assert!(s.is_empty());
        }
    }

    #[test]
    fn varint_lengths_and_errors() {
        let mut out = Vec::new();
        put_varint(&mut out, 127);
        assert_eq!(out, [0x7f]);
        out.clear();
        put_varint(&mut out, 128);
        assert_eq!(out, [0x80, 0x01]);
        out.clear();
        put_varint(&mut out, u64::MAX);
        assert_eq!(out.len(), 10);
        assert!(get_varint(&mut &[0x80u8][..]).is_err());
        assert!(get_varint(&mut &[][..]).is_err());
        assert!(get_varint(&mut &[0xffu8; 10][..]).is_err());
        assert!(get_varint(&mut &[0x80u8; 11][..]).is_err());
    }

    #[test]
    fn directory_round_trip() {
        let entries = vec![
            Entry {
                tile_id: 0,
                offset: 0,
                length: 10,
                run_length: 1,
            },
            Entry {
                tile_id: 5,
                offset: 10,
                length: 7,
                run_length: 3,
            },
            Entry {
                tile_id: 90,
                offset: 3,
                length: 7,
                run_length: 1,
            },
            Entry {
                tile_id: 1 << 40,
                offset: 1 << 33,
                length: 1,
                run_length: 0,
            },
        ];
        let dir = Directory { entries };
        for c in [Compression::None, Compression::Gzip] {
            let bytes = dir.encode(c).unwrap();
            assert_eq!(Directory::decode(c, bytes).unwrap(), dir);
        }
        assert_eq!(dir.find(4).unwrap().tile_id, 0);
        assert_eq!(dir.find(5).unwrap().tile_id, 5);
        assert!(Directory::default().find(0).is_none());
    }
}
