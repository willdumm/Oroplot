use approx::assert_abs_diff_eq;
use geo_util::LonLatAlt;
use monoplot::{Camera, CameraParams, Distortion, Intrinsics, Orientation};
use nalgebra::Vector3;

fn cam(yaw: f64, pitch: f64, roll: f64) -> Camera {
    Camera::with_refraction(
        LonLatAlt::new(8.0, 46.0, 1000.0),
        Orientation::new(yaw, pitch, roll),
        Intrinsics::pinhole(1000.0, 1000.0, 800.0, 600.0),
        1600,
        1200,
        0.0,
    )
}

#[test]
fn distortion_round_trip() {
    let d = Distortion {
        k1: -0.12,
        k2: 0.03,
        p1: 1e-3,
        p2: -5e-4,
        k3: 0.002,
    };
    for i in -10..=10 {
        for j in -8..=8 {
            let (x, y) = (i as f64 * 0.06, j as f64 * 0.06);
            let (xd, yd) = d.distort(x, y);
            let (xu, yu) = d.undistort(xd, yd);
            assert_abs_diff_eq!(xu, x, epsilon = 1e-10);
            assert_abs_diff_eq!(yu, y, epsilon = 1e-10);
        }
    }
    let intr = Intrinsics {
        distortion: d,
        ..Intrinsics::pinhole(1000.0, 1010.0, 800.0, 600.0)
    };
    let px = intr.to_pixel(0.3, -0.2);
    let (x, y) = intr.from_pixel(px);
    assert_abs_diff_eq!(x, 0.3, epsilon = 1e-10);
    assert_abs_diff_eq!(y, -0.2, epsilon = 1e-10);
}

#[test]
fn orientation_matrix_round_trip() {
    for &(y, p, r) in &[
        (0.0, 0.0, 0.0),
        (37.0, 5.0, -2.0),
        (271.5, -12.0, 8.0),
        (180.0, 30.0, 0.5),
        (359.0, 0.1, -20.0),
    ] {
        let m = Orientation::new(y, p, r).enu_from_cam();
        assert_abs_diff_eq!(m.determinant(), 1.0, epsilon = 1e-12);
        assert_abs_diff_eq!(
            m * m.transpose(),
            nalgebra::Matrix3::identity(),
            epsilon = 1e-12
        );
        let o = Orientation::from_enu_from_cam(&m);
        assert_abs_diff_eq!(o.yaw, y, epsilon = 1e-9);
        assert_abs_diff_eq!(o.pitch, p, epsilon = 1e-9);
        assert_abs_diff_eq!(o.roll, r, epsilon = 1e-9);
    }
}

#[test]
fn axis_conventions() {
    // Yaw 90°: looking east, so a point due east at camera height is centred.
    let c = cam(90.0, 0.0, 0.0);
    let east = c.frame().enu_to_geodetic(&Vector3::new(1000.0, 0.0, 0.0));
    let px = c.project(east).unwrap();
    assert_abs_diff_eq!(px[0], 800.0, epsilon = 1e-6);
    assert_abs_diff_eq!(px[1], 600.0, epsilon = 1e-6);
    // A point to the north (left of an east-facing camera) appears left.
    let north = c.frame().enu_to_geodetic(&Vector3::new(1000.0, 300.0, 0.0));
    assert!(c.project(north).unwrap()[0] < 800.0);
    // Something higher appears higher (smaller y).
    let up = c.frame().enu_to_geodetic(&Vector3::new(1000.0, 0.0, 100.0));
    assert!(c.project(up).unwrap()[1] < 600.0);
    // Pitching up moves the horizon down the image.
    let pitched = cam(90.0, 10.0, 0.0);
    assert!(pitched.project(east).unwrap()[1] > 600.0);
    // Positive roll turns the camera clockwise: a horizon point on the right rises.
    let rolled = cam(90.0, 0.0, 5.0);
    let right = rolled
        .frame()
        .enu_to_geodetic(&Vector3::new(1000.0, -300.0, 0.0));
    assert!(rolled.project(right).unwrap()[1] < 600.0);
    // Behind the camera.
    let west = c.frame().enu_to_geodetic(&Vector3::new(-1000.0, 0.0, 0.0));
    assert!(c.project(west).is_none());
}

#[test]
fn pixel_ray_round_trip() {
    let c = cam(123.0, -4.0, 2.0);
    for px in [[0.0, 0.0], [800.0, 600.0], [1599.0, 37.0], [250.5, 1100.25]] {
        let dir = c.pixel_to_enu_dir(px);
        let back = c.enu_dir_to_pixel(&dir).unwrap();
        assert_abs_diff_eq!(back[0], px[0], epsilon = 1e-8);
        assert_abs_diff_eq!(back[1], px[1], epsilon = 1e-8);
    }
}

#[test]
fn focal_from_35mm_equivalent() {
    let i = Intrinsics::from_35mm_equivalent(26.0, 4032, 3024);
    assert_abs_diff_eq!(i.fx, 26.0 * 5040.0 / 36f64.hypot(24.0), epsilon = 1e-9);
    assert_eq!((i.cx, i.cy), (2016.0, 1512.0));
    assert!(i.refine_focal);
}

#[test]
fn focal_from_35mm_equivalent_of_a_recorded_frame() {
    let fov = |i: &Intrinsics, w: f64| 2.0 * (w / 2.0 / i.fx).atan().to_degrees();
    let sensor = Intrinsics::from_35mm_equivalent(26.0, 4032, 3024);
    // iPhone 16:9 still: 4032x2268 stored, EXIF frame 4032x3024, 26 mm. Same width, so
    // the same focal and horizontal FOV as the 4:3 frame (67.3°), not 71.9° from its
    // own diagonal.
    let crop = Intrinsics::from_35mm_equivalent_of_frame(26.0, 4032, 2268, Some((4032, 3024)));
    assert_abs_diff_eq!(crop.fx, sensor.fx, epsilon = 1e-9);
    assert_abs_diff_eq!(fov(&crop, 4032.0), 67.3, epsilon = 0.05);
    assert_eq!((crop.cx, crop.cy), (2016.0, 1134.0));
    let own = Intrinsics::from_35mm_equivalent(26.0, 4032, 2268);
    assert_abs_diff_eq!(fov(&own, 4032.0), 71.9, epsilon = 0.05);
    // Rotated (frame given before EXIF rotation), resized to half, or both.
    let portrait = Intrinsics::from_35mm_equivalent_of_frame(26.0, 2268, 4032, Some((4032, 3024)));
    assert_abs_diff_eq!(portrait.fx, sensor.fx, epsilon = 1e-9);
    let half = Intrinsics::from_35mm_equivalent_of_frame(26.0, 1008, 567, Some((4032, 3024)));
    assert_abs_diff_eq!(half.fx, sensor.fx / 4.0, epsilon = 1e-9);
    // A missing or zero frame falls back to the image.
    for f in [None, Some((0, 3024))] {
        let i = Intrinsics::from_35mm_equivalent_of_frame(26.0, 4032, 2268, f);
        assert_abs_diff_eq!(i.fx, own.fx, epsilon = 1e-9);
    }
}

#[test]
fn camera_params_json_round_trip() {
    let c = cam(12.0, 3.0, -1.0);
    let json = serde_json::to_string(&CameraParams::from(&c)).unwrap();
    let back: Camera = serde_json::from_str::<CameraParams>(&json).unwrap().into();
    assert_eq!(CameraParams::from(&back), CameraParams::from(&c));
    let p = LonLatAlt::new(8.01, 46.02, 1500.0);
    assert_eq!(back.project(p), c.project(p));
}
