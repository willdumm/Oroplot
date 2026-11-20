//! Analytic terrain for tests, demos and synthetic evaluation.

use crate::{FnSource, Terrain, TileSource};

/// A Gaussian peak.
#[derive(Debug, Clone, Copy)]
pub struct Peak {
    pub lon: f64,
    pub lat: f64,
    /// Height above the base level (m).
    pub height: f64,
    /// Standard deviation of the Gaussian (m).
    pub sigma: f64,
}

/// Base level plus a sum of Gaussian peaks, using a local equirectangular
/// approximation for distances (accurate enough for test terrain).
pub fn peaks_fn(base: f64, peaks: Vec<Peak>) -> impl Fn(f64, f64) -> f32 + Send + Sync + Clone {
    move |lon, lat| {
        let mut h = base;
        for p in &peaks {
            let dy = (lat - p.lat) * 111_195.0;
            let dx = (lon - p.lon) * 111_195.0 * p.lat.to_radians().cos();
            h += p.height * (-(dx * dx + dy * dy) / (2.0 * p.sigma * p.sigma)).exp();
        }
        h as f32
    }
}

/// A ring of mountains around (lon, lat) with a few nearer hills: a distinctive
/// 360° skyline for horizon and pose tests. The viewpoint sits at `base` m.
pub fn test_range(lon: f64, lat: f64) -> Vec<Peak> {
    let km = |dx: f64, dy: f64| {
        (
            lon + dx * 1000.0 / (111_195.0 * lat.to_radians().cos()),
            lat + dy * 1000.0 / 111_195.0,
        )
    };
    let spec: [(f64, f64, f64, f64); 9] = [
        (0.0, 12.0, 2200.0, 2500.0),
        (7.0, 9.0, 1600.0, 1500.0),
        (14.0, -3.0, 2600.0, 3000.0),
        (6.0, -15.0, 1900.0, 2000.0),
        (-9.0, -10.0, 1400.0, 1800.0),
        (-16.0, 4.0, 2400.0, 3500.0),
        (-6.0, 14.0, 1200.0, 1200.0),
        (2.0, 3.0, 300.0, 400.0),
        (-2.5, -2.0, 250.0, 500.0),
    ];
    spec.iter()
        .map(|&(dx, dy, height, sigma)| {
            let (plon, plat) = km(dx, dy);
            Peak {
                lon: plon,
                lat: plat,
                height,
                sigma,
            }
        })
        .collect()
}

/// A single-source terrain from a function, with 256 px tiles up to `max_zoom`.
pub fn terrain_from_fn<F>(f: F, max_zoom: u8) -> Terrain
where
    F: Fn(f64, f64) -> f32 + Send + Sync + 'static,
{
    let src: Box<dyn TileSource> = Box::new(FnSource::new(f, 0, max_zoom, 256));
    Terrain::new(vec![src], 256 << 20).expect("valid synthetic terrain")
}
