//! Just enough of the Mapbox Vector Tile format to write one layer of lines.

fn varint(out: &mut Vec<u8>, mut v: u64) {
    while v > 127 {
        out.push(v as u8 | 128);
        v >>= 7;
    }
    out.push(v as u8);
}

fn bytes(out: &mut Vec<u8>, field: u64, data: &[u8]) {
    varint(out, field << 3 | 2);
    varint(out, data.len() as u64);
    out.extend_from_slice(data);
}

fn number(out: &mut Vec<u8>, field: u64, v: u64) {
    varint(out, field << 3);
    varint(out, v);
}

fn zigzag(v: i32) -> u64 {
    ((v << 1) ^ (v >> 31)) as u32 as u64
}

pub struct Lines {
    pub lines: Vec<Vec<(i32, i32)>>,
    /// One integer for each of the layer's keys.
    pub values: Vec<i64>,
}

/// A tile with one layer; each feature is a set of lines with integer properties named by `keys`.
pub fn encode(layer: &str, extent: u32, keys: &[&str], features: &[Lines]) -> Vec<u8> {
    let mut body = Vec::new();
    number(&mut body, 15, 2);
    bytes(&mut body, 1, layer.as_bytes());
    let mut values: Vec<i64> = Vec::new();
    for f in features {
        let mut tags = Vec::new();
        for (k, v) in f.values.iter().enumerate() {
            let at = values.iter().position(|w| w == v).unwrap_or_else(|| {
                values.push(*v);
                values.len() - 1
            });
            varint(&mut tags, k as u64);
            varint(&mut tags, at as u64);
        }
        let mut geometry = Vec::new();
        let (mut x, mut y) = (0, 0);
        for line in f.lines.iter().filter(|l| l.len() > 1) {
            for (i, &(px, py)) in line.iter().enumerate() {
                match i {
                    0 => varint(&mut geometry, 1 << 3 | 1),
                    1 => varint(&mut geometry, ((line.len() - 1) as u64) << 3 | 2),
                    _ => {}
                }
                varint(&mut geometry, zigzag(px - x));
                varint(&mut geometry, zigzag(py - y));
                (x, y) = (px, py);
            }
        }
        let mut feature = Vec::new();
        bytes(&mut feature, 2, &tags);
        number(&mut feature, 3, 2);
        bytes(&mut feature, 4, &geometry);
        bytes(&mut body, 2, &feature);
    }
    for k in keys {
        bytes(&mut body, 3, k.as_bytes());
    }
    for v in values {
        let mut value = Vec::new();
        number(&mut value, 4, v as u64);
        bytes(&mut body, 4, &value);
    }
    number(&mut body, 5, extent as u64);
    let mut out = Vec::new();
    bytes(&mut out, 3, &body);
    out
}

/// A feature of any tile, with its text properties only.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Feature {
    pub layer: String,
    pub texts: Vec<(String, String)>,
    /// Where it starts, in parts of the tile from its north-west corner.
    pub at: [f64; 2],
}

impl Feature {
    pub fn text(&self, key: &str) -> Option<&str> {
        self.texts.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }
}

/// The fields of a message: number, value if it is one, bytes if it has them. Ends at the first damage.
struct Fields<'a>(&'a [u8]);

fn take(data: &mut &[u8]) -> Option<u64> {
    let mut v = 0;
    for shift in (0..64).step_by(7) {
        let (&b, rest) = data.split_first()?;
        *data = rest;
        v |= u64::from(b & 127) << shift;
        if b < 128 {
            return Some(v);
        }
    }
    None
}

impl<'a> Iterator for Fields<'a> {
    type Item = (u64, u64, &'a [u8]);

    fn next(&mut self) -> Option<Self::Item> {
        let key = take(&mut self.0)?;
        let (value, length) = match key & 7 {
            0 => (take(&mut self.0)?, 0),
            1 => (0, 8),
            2 => (0, usize::try_from(take(&mut self.0)?).ok()?),
            5 => (0, 4),
            _ => return None,
        };
        let (data, rest) = self.0.split_at_checked(length)?;
        self.0 = rest;
        Some((key >> 3, value, data))
    }
}

fn numbers(mut data: &[u8]) -> impl Iterator<Item = u64> + '_ {
    std::iter::from_fn(move || take(&mut data))
}

/// The features of these layers that have a text `key`.
pub fn read(tile: &[u8], layers: &[&str], key: &str) -> Vec<Feature> {
    let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
    let mut all = Vec::new();
    for (_, _, layer) in Fields(tile).filter(|f| f.0 == 3) {
        let name = Fields(layer).find(|f| f.0 == 1).map(|f| text(f.2)).unwrap_or_default();
        if !layers.contains(&name.as_str()) {
            continue;
        }
        let keys: Vec<_> = Fields(layer).filter(|f| f.0 == 3).map(|f| text(f.2)).collect();
        let values: Vec<_> = Fields(layer).filter(|f| f.0 == 4).map(|f| Fields(f.2).find(|v| v.0 == 1).map(|v| text(v.2))).collect();
        let extent = Fields(layer).find(|f| f.0 == 5).map_or(4096, |f| f.1) as f64;
        for (_, _, feature) in Fields(layer).filter(|f| f.0 == 2) {
            let part = |n| Fields(feature).find(move |f| f.0 == n).map(|f| f.2).unwrap_or_default();
            let tags: Vec<_> = numbers(part(2)).map(|n| n as usize).collect();
            let texts: Vec<_> = tags.chunks_exact(2).filter_map(|t| Some((keys.get(t[0])?.clone(), values.get(t[1])?.clone()?))).collect();
            // The first command moves from the corner to the start.
            let mut start = numbers(part(4)).skip(1).map(|n| ((n >> 1) as i64 ^ -((n & 1) as i64)) as f64 / extent);
            if let (true, Some(x), Some(y)) = (texts.iter().any(|t| t.0 == key), start.next(), start.next()) {
                all.push(Feature { layer: name.clone(), texts, at: [x, y] });
            }
        }
    }
    all
}
