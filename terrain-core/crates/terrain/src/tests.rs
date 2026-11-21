use super::*;
use crate::synthetic::{peaks_fn, terrain_from_fn, Peak};
use crate::tile::encode_terrarium_webp;
use approx::assert_abs_diff_eq;
use geo_util::LonLatAlt;
use pmtiles_sync::{write_archive, MemSource, Reader, TileType, WriterOptions};

const LON: f64 = 8.0;
const LAT: f64 = 46.0;

/// A function linear in Web Mercator coordinates; bilinear interpolation of
/// pixel-centre samples reproduces it exactly.
fn mercator_plane(lon: f64, lat: f64) -> f32 {
    let (x0, y0) = (mercator_x(LON), mercator_y(LAT));
    (1500.0 + 4.0e6 * (mercator_x(lon) - x0) - 2.5e6 * (mercator_y(lat) - y0)) as f32
}

fn grid_points() -> impl Iterator<Item = (f64, f64)> {
    (0..25).flat_map(|i| {
        (0..25).map(move |j| {
            (
                LON - 0.05 + i as f64 * 0.0041,
                LAT - 0.05 + j as f64 * 0.0039,
            )
        })
    })
}

#[test]
fn bilinear_sampling_is_exact_on_mercator_plane() {
    let t = terrain_from_fn(mercator_plane, 14);
    let mut s = t.sampler();
    for (lon, lat) in grid_points() {
        for z in [8, 11, 14] {
            let e = s.elevation_at_zoom(lon, lat, z).unwrap();
            assert_abs_diff_eq!(e, mercator_plane(lon, lat) as f64, epsilon = 2e-3);
        }
    }
}

#[test]
fn sampling_across_tile_corners_and_antimeridian() {
    let t = terrain_from_fn(mercator_plane, 6);
    let mut s = t.sampler();
    // Exactly on a z6 tile corner.
    let (lon, lat) = (
        tile::mercator_to_lon(33.0 / 64.0),
        tile::mercator_to_lat(22.0 / 64.0),
    );
    assert_abs_diff_eq!(
        s.elevation(lon, lat).unwrap(),
        mercator_plane(lon, lat) as f64,
        epsilon = 2e-3
    );
    // Interpolation across the antimeridian blends both sides of the world.
    let flat = terrain_from_fn(|lon, _| if lon > 0.0 { 100.0 } else { 0.0 }, 4);
    let e = flat.elevation(180.0, 10.0).unwrap();
    assert!(e > 0.0 && e < 100.0, "{e}");
}

#[test]
fn regional_source_takes_priority_with_fallback() {
    let regional: Box<dyn TileSource> = Box::new(
        FnSource::new(|lon, lat| mercator_plane(lon, lat) + 100.0, 13, 15, 256).with_bounds([
            LON - 0.02,
            LAT - 0.02,
            LON + 0.02,
            LAT + 0.02,
        ]),
    );
    let planet: Box<dyn TileSource> = Box::new(FnSource::new(mercator_plane, 0, 12, 256));
    let t = Terrain::new(vec![regional, planet], 64 << 20).unwrap();
    assert_eq!(t.max_zoom(), 15);
    let inside = t.elevation(LON, LAT).unwrap();
    assert_abs_diff_eq!(
        inside,
        mercator_plane(LON, LAT) as f64 + 100.0,
        epsilon = 2e-3
    );
    let outside = t.elevation(LON + 0.5, LAT).unwrap();
    assert_abs_diff_eq!(
        outside,
        mercator_plane(LON + 0.5, LAT) as f64,
        epsilon = 2e-3
    );
    // A coarse request inside the region uses the planet data.
    let coarse = t.sampler().elevation_at_zoom(LON, LAT, 10).unwrap();
    assert_abs_diff_eq!(coarse, mercator_plane(LON, LAT) as f64, epsilon = 2e-3);
}

#[test]
fn missing_data_returns_none() {
    let src: Box<dyn TileSource> =
        Box::new(FnSource::new(mercator_plane, 5, 10, 256).with_bounds([
            LON - 0.1,
            LAT - 0.1,
            LON + 0.1,
            LAT + 0.1,
        ]));
    let t = Terrain::new(vec![src], 16 << 20).unwrap();
    assert!(t.elevation(LON, LAT).is_some());
    assert!(t.elevation(-70.0, -30.0).is_none());
}

#[test]
fn small_cache_still_correct() {
    let src: Box<dyn TileSource> = Box::new(FnSource::new(mercator_plane, 0, 14, 256));
    let t = Terrain::new(vec![src], 0).unwrap(); // clamps to the minimum capacity
    let mut s = t.sampler();
    for (lon, lat) in grid_points().step_by(7) {
        assert_abs_diff_eq!(
            s.elevation(lon, lat).unwrap(),
            mercator_plane(lon, lat) as f64,
            epsilon = 2e-3
        );
    }
}

fn pmtiles_terrain(
    f: impl Fn(f64, f64) -> f32 + Send + Sync + Clone + 'static,
    zooms: std::ops::RangeInclusive<u8>,
) -> Terrain {
    let gen = FnSource::new(f, 0, 20, 512);
    let mut tiles = Vec::new();
    for z in zooms {
        let k = (1u64 << z) as f64;
        let (x0, x1) = (
            (mercator_x(LON - 0.03) * k) as u32,
            (mercator_x(LON + 0.03) * k) as u32,
        );
        let (y0, y1) = (
            (mercator_y(LAT + 0.03) * k) as u32,
            (mercator_y(LAT - 0.03) * k) as u32,
        );
        for x in x0..=x1 {
            for y in y0..=y1 {
                let tile = gen.render(TileId::new(z, x, y));
                tiles.push(((z, x, y), encode_terrarium_webp(&tile).unwrap()));
            }
        }
    }
    let mut buf = Vec::new();
    let opts = WriterOptions {
        tile_type: TileType::Webp,
        ..WriterOptions::default()
    };
    write_archive(&mut buf, tiles, &opts).unwrap();
    let src = PmtilesSource::new(Reader::new(MemSource(buf)).unwrap(), 512).unwrap();
    Terrain::new(vec![Box::new(src)], 64 << 20).unwrap()
}

#[test]
fn pmtiles_webp_archive_matches_source_function() {
    let t = pmtiles_terrain(mercator_plane, 10..=12);
    assert_eq!(t.max_zoom(), 12);
    let mut s = t.sampler();
    for (lon, lat) in
        grid_points().filter(|(lon, lat)| (lon - LON).abs() < 0.02 && (lat - LAT).abs() < 0.02)
    {
        // Terrarium quantises to 1/256 m.
        assert_abs_diff_eq!(
            s.elevation(lon, lat).unwrap(),
            mercator_plane(lon, lat) as f64,
            epsilon = 0.01
        );
    }
}

#[test]
fn pmtiles_rejects_non_dem_image_types() {
    let mut buf = Vec::new();
    let opts = WriterOptions {
        tile_type: TileType::Jpeg,
        ..WriterOptions::default()
    };
    write_archive(&mut buf, vec![((0, 0, 0), vec![1, 2, 3])], &opts).unwrap();
    assert!(PmtilesSource::new(Reader::new(MemSource(buf)).unwrap(), 512).is_err());
}

#[test]
fn lod_zoom_decreases_with_distance() {
    let t = terrain_from_fn(mercator_plane, 17);
    let zs: Vec<u8> = [10.0, 500.0, 2_000.0, 10_000.0, 30_000.0, 100_000.0]
        .iter()
        .map(|&d| t.zoom_for_distance(LAT, d))
        .collect();
    assert!(zs.windows(2).all(|w| w[0] >= w[1]), "{zs:?}");
    assert_eq!(zs[0], 17);
    // The plan's rule of thumb: z10–z12 beyond ~20 km.
    assert!((9..=12).contains(&zs[4]), "{zs:?}");
}

#[test]
fn ray_cast_flat_ground_matches_sphere_geometry() {
    let t = terrain_from_fn(|_, _| 500.0, 14);
    let mut s = t.sampler();
    let sphere = LocalSphere::with_default_refraction(LonLatAlt::new(LON, LAT, 1500.0));
    for el_deg in [-30.0f64, -5.0, -1.0] {
        let el = el_deg.to_radians();
        let hit = s
            .ray_cast(&sphere, 0.7, el, &RayCastOptions::default())
            .expect("ray hits flat ground");
        // Independently solve ray_height(d) = 500 by bisection, bracketed by the
        // ray's lowest point (beyond it the curved-Earth ray climbs again).
        let (mut lo, mut hi) = (0.0, -el * sphere.effective_radius(0.7));
        for _ in 0..100 {
            let mid = 0.5 * (lo + hi);
            if sphere.ray_height(0.7, el, mid).unwrap() > 500.0 {
                lo = mid
            } else {
                hi = mid
            }
        }
        assert_abs_diff_eq!(hit.ground_distance, lo, epsilon = 0.05);
        assert_abs_diff_eq!(hit.height, 500.0, epsilon = 1e-3);
    }
    // At -0.3° the ray bottoms out ~100 m below the camera and clears the plain.
    assert!(s
        .ray_cast(
            &sphere,
            0.7,
            (-0.3f64).to_radians(),
            &RayCastOptions::default()
        )
        .is_none());
}

#[test]
fn ray_cast_misses_upward_and_beyond_range() {
    let t = terrain_from_fn(|_, _| 500.0, 14);
    let mut s = t.sampler();
    let sphere = LocalSphere::with_default_refraction(LonLatAlt::new(LON, LAT, 1500.0));
    assert!(s
        .ray_cast(&sphere, 0.0, 0.01, &RayCastOptions::default())
        .is_none());
    let short = RayCastOptions {
        max_dist: 1000.0,
        ..RayCastOptions::default()
    };
    assert!(s.ray_cast(&sphere, 0.0, -0.1, &short).is_none()); // would hit at ~10 km
}

#[test]
fn ray_cast_grazes_peak() {
    // A peak 5 km north rising 1000 m above a 0 m plain; camera at 0 m + 2 m.
    let peak = Peak {
        lon: LON,
        lat: LAT + 5000.0 / 111_195.0,
        height: 1000.0,
        sigma: 600.0,
    };
    let t = terrain_from_fn(peaks_fn(0.0, vec![peak]), 15);
    let mut s = t.sampler();
    let sphere = LocalSphere::with_default_refraction(LonLatAlt::new(LON, LAT, 2.0));
    let top = sphere.elevation_angle(0.0, 5000.0, 1000.0);
    let hit = s
        .ray_cast(&sphere, 0.0, top - 0.002, &RayCastOptions::default())
        .expect("hits below the summit");
    assert!((hit.ground_distance - 5000.0).abs() < 600.0, "{hit:?}");
    assert!(hit.height > 900.0);
    assert!(s
        .ray_cast(&sphere, 0.0, top + 0.002, &RayCastOptions::default())
        .is_none());
}

#[test]
fn concurrent_samplers_agree() {
    let t = terrain_from_fn(mercator_plane, 14);
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| {
                let mut s = t.sampler();
                for (lon, lat) in grid_points() {
                    assert_abs_diff_eq!(
                        s.elevation(lon, lat).unwrap(),
                        mercator_plane(lon, lat) as f64,
                        epsilon = 2e-3
                    );
                }
            });
        }
    });
}

#[test]
fn forget_absent_retries_tiles_that_appeared() {
    use std::sync::atomic::AtomicBool;
    struct Late(Arc<AtomicBool>);
    impl TileSource for Late {
        fn min_zoom(&self) -> u8 {
            0
        }
        fn max_zoom(&self) -> u8 {
            3
        }
        fn tile_size(&self) -> u32 {
            4
        }
        fn fetch(&self, _: TileId) -> Result<Option<ElevationTile>, TerrainError> {
            Ok(self.0.load(Ordering::Relaxed).then(|| ElevationTile {
                size: 4,
                data: vec![7.0; 16],
            }))
        }
    }
    let ready = Arc::new(AtomicBool::new(false));
    let t = Terrain::new(vec![Box::new(Late(ready.clone()))], 1 << 20).unwrap();
    assert_eq!(t.elevation(8.0, 46.0), None);
    ready.store(true, Ordering::Relaxed);
    // The absence is cached until forgotten.
    assert_eq!(t.elevation(8.0, 46.0), None);
    t.forget_absent();
    assert_eq!(t.elevation(8.0, 46.0), Some(7.0));
    // Present tiles survive a forget.
    let loads = t.tile_loads();
    t.forget_absent();
    assert_eq!(t.elevation(8.0, 46.0), Some(7.0));
    assert_eq!(t.tile_loads(), loads);
}

#[test]
fn stitched_256_matches_a_native_512_source() {
    let f = peaks_fn(500.0, crate::synthetic::test_range(LON, LAT));
    let native = FnSource::new(f.clone(), 0, 8, 512);
    let small = Stitched256::new(FnSource::new(f, 0, 9, 256)).unwrap();
    assert_eq!(
        (small.min_zoom(), small.max_zoom(), small.tile_size()),
        (0, 8, 512)
    );
    for id in [
        TileId::new(8, 133, 90),
        TileId::new(5, 16, 11),
        TileId::new(0, 0, 0),
    ] {
        let a = native.fetch(id).unwrap().unwrap();
        let b = small.fetch(id).unwrap().unwrap();
        assert_eq!(b.size, 512);
        for (x, y) in a.data.iter().zip(&b.data) {
            assert_abs_diff_eq!(*x, *y, epsilon = 1e-2);
        }
    }
}

#[test]
fn stitched_256_with_a_missing_child_is_absent_and_requests_all_children() {
    use std::sync::Mutex;
    struct Recording(Mutex<Vec<TileId>>);
    impl TileSource for Recording {
        fn min_zoom(&self) -> u8 {
            1
        }
        fn max_zoom(&self) -> u8 {
            4
        }
        fn tile_size(&self) -> u32 {
            256
        }
        fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError> {
            self.0.lock().unwrap().push(id);
            // Only the first child exists.
            Ok(
                (id.x.is_multiple_of(2) && id.y.is_multiple_of(2)).then(|| ElevationTile {
                    size: 256,
                    data: vec![1.0; 256 * 256],
                }),
            )
        }
    }
    let s = Stitched256::new(Recording(Mutex::new(Vec::new()))).unwrap();
    assert_eq!((s.min_zoom(), s.max_zoom()), (0, 3));
    assert!(s.fetch(TileId::new(2, 1, 1)).unwrap().is_none());
    assert_eq!(s.inner.0.lock().unwrap().len(), 4);
    assert!(Stitched256::new(FnSource::new(|_, _| 0.0, 0, 3, 512)).is_err());
    assert!(Stitched256::new(FnSource::new(|_, _| 0.0, 0, 0, 256)).is_err());
}

#[test]
fn mixed_tile_sizes_combine_in_one_terrain() {
    let f = peaks_fn(500.0, crate::synthetic::test_range(LON, LAT));
    let fine: Box<dyn TileSource> =
        Box::new(FnSource::new(|_, _| 123.0, 9, 10, 512).with_bounds([
            LON - 0.2,
            LAT - 0.2,
            LON + 0.2,
            LAT + 0.2,
        ]));
    let coarse: Box<dyn TileSource> =
        Box::new(Stitched256::new(FnSource::new(f.clone(), 1, 9, 256)).unwrap());
    let t = Terrain::new(vec![fine, coarse], 64 << 20).unwrap();
    assert_eq!(t.tile_size(), 512);
    assert_eq!(t.max_zoom(), 10);
    // Inside the fine source's bounds it wins; outside, the stitched one answers.
    assert_abs_diff_eq!(t.elevation(LON, LAT).unwrap(), 123.0, epsilon = 1e-3);
    let far = t.elevation(LON + 1.0, LAT + 1.0).unwrap();
    assert_abs_diff_eq!(far, f(LON + 1.0, LAT + 1.0) as f64, epsilon = 60.0);
}

#[test]
fn absent_fine_tiles_fall_back_to_coarser_zooms() {
    // z12 exists only inside a small box; z8 exists everywhere.
    let f = peaks_fn(500.0, crate::synthetic::test_range(LON, LAT));
    let fine: Box<dyn TileSource> =
        Box::new(FnSource::new(|_, _| 999.0, 12, 12, 512).with_bounds([
            LON - 0.01,
            LAT - 0.01,
            LON + 0.01,
            LAT + 0.01,
        ]));
    let coarse: Box<dyn TileSource> = Box::new(FnSource::new(f.clone(), 0, 8, 512));
    let t = Terrain::new(vec![fine, coarse], 64 << 20).unwrap();
    let mut s = t.sampler();
    // Asking for z12 far outside the box is answered from z8, not "no terrain".
    let e = s.elevation_at_zoom(LON + 0.5, LAT, 12).unwrap();
    assert_abs_diff_eq!(e, f(LON + 0.5, LAT) as f64, epsilon = 60.0);
    assert_abs_diff_eq!(
        s.elevation_at_zoom(LON, LAT, 12).unwrap(),
        999.0,
        epsilon = 1e-3
    );
    // The LOD policy only asks for fine zooms near the camera.
    assert_eq!(t.zoom_for_distance(LAT, 100.0), 12);
    assert!(t.zoom_for_distance(LAT, 20_000.0) < 12);
    assert!(t.zoom_for_distance(LAT, 100_000.0) <= 9);
}

#[test]
fn pmtiles_png_mapbox_archive_decodes() {
    use crate::tile::{encode_dem_png, Encoding};
    let size = 512;
    let tile = ElevationTile {
        size,
        data: (0..size * size)
            .map(|i| 1000.0 + (i % 512) as f32 * 0.5)
            .collect(),
    };
    let mut buf = Vec::new();
    let opts = WriterOptions {
        tile_type: TileType::Png,
        ..WriterOptions::default()
    };
    let png = encode_dem_png(&tile, Encoding::Mapbox).unwrap();
    write_archive(&mut buf, vec![((0, 0, 0), png)], &opts).unwrap();
    let src = PmtilesSource::new(Reader::new(MemSource(buf)).unwrap(), 512)
        .unwrap()
        .with_encoding(Encoding::Mapbox);
    let got = src.fetch(TileId::new(0, 0, 0)).unwrap().unwrap();
    assert_abs_diff_eq!(got.get(100, 5), 1050.0, epsilon = 0.06);
}
