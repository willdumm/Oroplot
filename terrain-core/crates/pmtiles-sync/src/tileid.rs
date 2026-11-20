//! Conversion between `(z, x, y)` and PMTiles Hilbert tile IDs.

/// Number of tiles in all zoom levels below `z`.
fn zoom_base(z: u8) -> u64 {
    (((1u128 << (2 * z as u32)) - 1) / 3) as u64
}

/// Returns the PMTiles tile ID of tile `(z, x, y)`. Coordinates must be `< 2^z`.
pub fn zxy_to_tile_id(z: u8, x: u32, y: u32) -> u64 {
    let n = 1u64 << z;
    let (mut x, mut y) = (x as u64, y as u64);
    let mut d = 0u64;
    let mut s = n / 2;
    while s > 0 {
        let rx = (x & s > 0) as u64;
        let ry = (y & s > 0) as u64;
        d += s * s * ((3 * rx) ^ ry);
        if ry == 0 {
            if rx == 1 {
                x = n - 1 - x;
                y = n - 1 - y;
            }
            std::mem::swap(&mut x, &mut y);
        }
        s /= 2;
    }
    zoom_base(z) + d
}

/// Inverse of [`zxy_to_tile_id`].
pub fn tile_id_to_zxy(id: u64) -> (u8, u32, u32) {
    let mut z = 0u8;
    while id >= zoom_base(z + 1) {
        z += 1;
    }
    let mut t = id - zoom_base(z);
    let n = 1u64 << z;
    let (mut x, mut y) = (0u64, 0u64);
    let mut s = 1u64;
    while s < n {
        let rx = 1 & (t / 2);
        let ry = 1 & (t ^ rx);
        if ry == 0 {
            if rx == 1 {
                x = s - 1 - x;
                y = s - 1 - y;
            }
            std::mem::swap(&mut x, &mut y);
        }
        x += s * rx;
        y += s * ry;
        t /= 4;
        s *= 2;
    }
    (z, x as u32, y as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_values() {
        assert_eq!(zxy_to_tile_id(0, 0, 0), 0);
        assert_eq!(zxy_to_tile_id(1, 0, 0), 1);
        assert_eq!(zxy_to_tile_id(1, 0, 1), 2);
        assert_eq!(zxy_to_tile_id(1, 1, 1), 3);
        assert_eq!(zxy_to_tile_id(1, 1, 0), 4);
        assert_eq!(zxy_to_tile_id(2, 0, 0), 5);
    }

    #[test]
    fn round_trip_low_zooms() {
        let mut expected = 0;
        for z in 0..=6u8 {
            for x in 0..1u32 << z {
                for y in 0..1u32 << z {
                    let id = zxy_to_tile_id(z, x, y);
                    assert_eq!(tile_id_to_zxy(id), (z, x, y));
                    assert!(id >= zoom_base(z) && id < zoom_base(z + 1));
                    expected += 1;
                    let _ = expected;
                }
            }
        }
    }

    #[test]
    fn ids_are_a_bijection_per_zoom() {
        let mut ids: Vec<u64> = (0..16u32)
            .flat_map(|x| (0..16u32).map(move |y| zxy_to_tile_id(4, x, y)))
            .collect();
        ids.sort_unstable();
        let base = zoom_base(4);
        assert!(ids.iter().enumerate().all(|(i, &id)| id == base + i as u64));
    }

    #[test]
    fn round_trip_high_zoom() {
        for (z, x, y) in [
            (17u8, 0u32, 0u32),
            (17, 12345, 98765),
            (17, 131071, 131071),
            (20, 524287, 1),
            (20, 1048575, 1048575),
            (20, 777777, 333333),
            (31, 2147483647, 123456789),
        ] {
            assert_eq!(tile_id_to_zxy(zxy_to_tile_id(z, x, y)), (z, x, y));
        }
    }
}
