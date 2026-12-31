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
