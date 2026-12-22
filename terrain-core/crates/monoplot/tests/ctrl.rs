//! The information-following control-point solve (`monoplot::ctrl`).

mod common;

use common::*;
use geo_util::ZeroGeoid;
use monoplot::ctrl::{
    information_at, observability, options_for, p2p_vertical, p3p, solve_ctrl, CtrlInput, CtrlOptions,
    HeightMode, Source,
};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama, RidgePoint};
use monoplot::project::unproject;
use monoplot::ridgehint::{
    hint_control_points, ridge_samples, ridge_world_points, solve_with_ridges, RidgeHint, RidgeHintOptions,
    RidgeSample,
};
use monoplot::solve::{solve, SolveInput};
use monoplot::{
    Camera, ControlPoint, MapEllipse, Orientation, PosePrior, PoseSigma, PositionMode, Session,
    SessionOptions, SolveOptions,
};
use nalgebra::{Matrix3, Vector3};
use std::sync::OnceLock;
use terrain::RayCastOptions;

const TRUTH: (f64, f64, f64) = (8.0, 2.0, 1.0);

fn truth() -> Camera {
    true_camera(&range(), TRUTH.0, TRUTH.1, TRUTH.2)
}

fn true_panorama() -> &'static Panorama {
    static P: OnceLock<Panorama> = OnceLock::new();
    P.get_or_init(|| {
        let cam = truth();
        Panorama::render(&range(), cam.position, cam.refraction_k, &HorizonOptions::default())
    })
}

fn skyline() -> Vec<[f64; 2]> {
    let cam = truth();
    (0..W)
        .step_by(8)
        .filter_map(|x| skyline_row(&cam, true_panorama(), x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
        .collect()
}

/// Noise-free control points at the given (column, rows below the skyline) pixels.
fn points(at: &[(f64, f64)]) -> Vec<ControlPoint> {
    let cam = truth();
    at.iter()
        .filter_map(|&(x, dy)| {
            let sky = skyline_row(&cam, true_panorama(), x)?;
            let px = [x, sky + dy];
            let world = unproject(&cam, &range(), px, &RayCastOptions::default())?;
            // The pixel of the world point exactly (unproject is a ray march).
            let px = cam.project(world)?;
            Some(ControlPoint {
                px,
                world,
                map_sigma_m: 0.0,
                map_ellipse: None,
            })
        })
        .collect()
}

/// The truth moved by `enu` (m) and turned by `dyaw`, `dpitch`, `droll` (°), at `agl`
/// above the ground there (`None`: keep the offset's height).
fn prior_at(enu: [f64; 3], d: [f64; 3]) -> Camera {
    let t = truth();
    let pos = t.frame().enu_to_geodetic(&Vector3::from(enu));
    let o = t.orientation;
    t.with_pose(pos, Orientation::new(o.yaw + d[0], o.pitch + d[1], o.roll + d[2]))
}

fn errors(a: &Camera, b: &Camera) -> (f64, f64, f64) {
    let d = a.frame().geodetic_to_enu(b.position);
    let o = angle_diff(a.orientation.yaw, b.orientation.yaw)
        .max((a.orientation.pitch - b.orientation.pitch).abs())
        .max((a.orientation.roll - b.orientation.roll).abs());
    (d.x.hypot(d.y), d.z.abs(), o)
}

fn input<'a>(
    prior: &'a Camera,
    control: &'a [ControlPoint],
    skyline: &'a [[f64; 2]],
    horizon: &'a HorizonOptions,
    solve: &'a SolveOptions,
    terrain: &'a terrain::Terrain,
) -> CtrlInput<'a> {
    CtrlInput {
        terrain,
        prior,
        sigma: PoseSigma::default(),
        control,
        skyline,
        horizon,
        solve,
        starts: &[],
    }
}

#[test]
fn p3p_recovers_a_random_pose() {
    let r = Orientation::new(37.0, -4.0, 2.0).enu_from_cam();
    let c = Vector3::new(120.0, -350.0, 900.0);
    let world = [
        Vector3::new(3000.0, 8000.0, 1500.0),
        Vector3::new(-2000.0, 5000.0, 1300.0),
        Vector3::new(800.0, 900.0, 950.0),
    ];
    let f = world.map(|p| (r.transpose() * (p - c)).normalize());
    let sols = p3p(&f, &world);
    assert!(!sols.is_empty() && sols.len() <= 4, "{} solutions", sols.len());
    let best = sols
        .iter()
        .map(|(rr, cc)| ((cc - c).norm(), (rr - r).norm()))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap();
    assert!(best.0 < 1e-4 && best.1 < 1e-8, "{best:?}");
    // Every solution reprojects the three points exactly.
    for (rr, cc) in &sols {
        for (fi, p) in f.iter().zip(&world) {
            let g = (rr.transpose() * (p - cc)).normalize();
            assert!((g - fi).norm() < 1e-7);
        }
    }
}

#[test]
fn p2p_with_known_vertical_recovers_yaw_and_position() {
    let (yaw, pitch, roll) = (213.0, 3.0, -1.5);
    let r: Matrix3<f64> = Orientation::new(yaw, pitch, roll).enu_from_cam();
    let c = Vector3::new(-400.0, 250.0, 1210.0);
    let world = [Vector3::new(-2500.0, -6000.0, 2100.0), Vector3::new(1500.0, -4000.0, 1100.0)];
    let b = world.map(|p| (r.transpose() * (p - c)).normalize());
    let sols = p2p_vertical(&b, &world, pitch, roll, None);
    let best = sols
        .iter()
        .map(|(y, cc)| ((cc - c).norm(), angle_diff(*y, yaw)))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .expect("a solution");
    assert!(best.0 < 1e-3 && best.1 < 1e-6, "{best:?} of {sols:?}");
}

/// Three noise-free points spread in depth and across the image; the prior is 2 km off
/// and its height unknown.
#[test]
fn three_points_recover_the_pose_from_a_2km_prior() {
    let t = range();
    let control = points(&[(250.0, 40.0), (800.0, 200.0), (1350.0, 90.0)]);
    assert_eq!(control.len(), 3);
    let prior = prior_at([1500.0, -1300.0, 400.0], [30.0, -3.0, 2.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Unknown,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &[], &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("{:?} source {:?} sigma {:?}", (dh, dz, dor), r.source, r.data_sigma);
    assert_eq!(r.source, Source::P3p);
    assert!(dh < 0.5 && dz < 0.5 && dor < 0.01, "{dh} m, {dz} m, {dor}°");
    // The position prior (15 m, 2 km away) conflicts with the points and is dropped.
    assert!(r.prior_conflict);
    assert_eq!(r.position_priors_kept, 0);
    // The old solve keeps the prior's position (15 m prior), and converts the offset
    // into a pose error.
    let old = solve(
        &SolveInput {
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &control,
            skyline: &[],
            panorama: None,
        },
        None,
        &SolveOptions::default(),
    );

    assert!(errors(&old.camera, &truth()).0 > 500.0);
}

/// Six points with one gross outlier, a 10% wrong focal and a 2 km-off prior: the
/// RANSAC rejects the outlier and the focal length is solved.
#[test]
fn six_points_with_an_outlier_and_unknown_focal() {
    let t = range();
    let mut control = points(&[
        (200.0, 30.0),
        (500.0, 250.0),
        (800.0, 80.0),
        (1100.0, 300.0),
        (1400.0, 50.0),
        (650.0, 120.0),
    ]);
    assert_eq!(control.len(), 6);
    control[2].px[0] += 250.0;
    let mut prior = prior_at([-2000.0, 300.0, 0.0], [-25.0, 2.0, -1.0]);
    let mut intr = prior.intrinsics.scaled_focal(1.10);
    intr.refine_focal = true;
    prior = prior.with_intrinsics(intr);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Unknown,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &[], &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    let df = r.solved.camera.intrinsics.fx / truth().intrinsics.fx - 1.0;
    println!("{:?} focal {df:.4} kept {:?}", (dh, dz, dor), r.priors_kept);
    assert!(!r.solved.quality.inliers[2]);
    assert!(r.focal_solved);
    assert!(df.abs() < 0.002, "focal error {:.2}%", df * 100.0);
    assert!(dh < 1.0 && dz < 1.0 && dor < 0.02, "{dh} m, {dz} m, {dor}°");
}

/// Two points and the skyline, the camera on the ground, the prior 2 km off: the
/// skyline gives pitch and roll, the two points (known vertical) give the rest.
#[test]
fn two_points_skyline_and_ground_recover_the_position() {
    let t = range();
    let control = points(&[(300.0, 60.0), (1300.0, 150.0)]);
    assert_eq!(control.len(), 2);
    let sky = skyline();
    let prior = prior_at([1200.0, 1600.0, 0.0], [20.0, 3.0, -1.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Ground,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &sky, &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("{:?} source {:?} renders {} sigma {:?}", (dh, dz, dor), r.source, r.renders, r.sigma);
    assert!(dh < 5.0 && dz < 3.0 && dor < 0.05, "{dh} m, {dz} m, {dor}°");
}

/// Two points on the ground a few metres from the camera, the prior 300 m off: the places
/// that see them at the right angle form a curve only metres across, which the locus scan
/// must still find.
#[test]
fn two_points_next_to_the_camera_recover_the_position() {
    let t = range();
    let cam = truth();
    let control: Vec<ControlPoint> = [[300.0, 1100.0], [1300.0, 1150.0]]
        .iter()
        .filter_map(|&px| {
            let world = unproject(&cam, &t, px, &RayCastOptions::default())?;
            Some(ControlPoint {
                px: cam.project(world)?,
                world,
                map_sigma_m: 0.0,
                map_ellipse: None,
            })
        })
        .collect();
    assert_eq!(control.len(), 2);
    for c in &control {
        let d = cam.frame().geodetic_to_enu(c.world).norm();
        assert!(d < 20.0, "a control point {d:.1} m away");
    }
    let sky = skyline();
    let prior = prior_at([240.0, 180.0, 0.0], [15.0, 4.0, -3.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Ground,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &sky, &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("{:?} source {:?} renders {}", (dh, dz, dor), r.source, r.renders);
    assert!(dh < 1.0 && dz < 1.0 && dor < 0.2, "{dh} m, {dz} m, {dor}°");
}

/// One point and the skyline at the true position with the compass 30° off: the
/// orientation is fixed.
#[test]
fn one_point_and_skyline_fix_the_orientation() {
    let t = range();
    let control = points(&[(900.0, 70.0)]);
    let sky = skyline();
    let prior = prior_at([0.0, 0.0, 0.0], [30.0, -3.0, 2.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions { yaw_search_deg: 40.0, ..SolveOptions::default() });
    let opts = CtrlOptions {
        height: HeightMode::Ground,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &sky, &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("{:?} data sigma {:?} sigma {:?}", (dh, dz, dor), r.data_sigma, r.sigma);
    assert!(dor < 0.05 && dh < 15.0 && dz < 3.0, "{dh} m, {dz} m, {dor}°");
    // Pitch and roll are well determined by the data, the position along the view is not;
    // the yaw marginal is wider (0.25°) because it trades against that position.
    assert!(r.data_sigma[0] < 0.5 && r.data_sigma[1] < 0.05 && r.data_sigma[2] < 0.1);
    assert!(r.data_weakest.sigma_m > 20.0);
}

/// Observability: with two points and no skyline or ground the position has two
/// unobservable directions; three points fix all six parameters.
#[test]
fn observability_counts_the_constraints() {
    let t = range();
    let cam = truth();
    let so = SolveOptions::default();
    let three = points(&[(250.0, 40.0), (800.0, 200.0), (1350.0, 90.0)]);
    let info = |c: &[ControlPoint], h: HeightMode| {
        information_at(&cam, &t, c, &[], None, h, false, &so, 0.0)
    };
    let (s3, _) = observability(&info(&three, HeightMode::Unknown));
    // Finite but loose: three points at 1–6 km with 2 px noise fix the position to ~60 m.
    assert!(s3[..6].iter().all(|&s| s < 100.0), "{s3:?}");
    let rank = |m: &nalgebra::DMatrix<f64>| {
        let e = m.clone().symmetric_eigen().eigenvalues;
        let top = e.max();
        e.iter().filter(|&&v| v > 1e-9 * top).count()
    };
    assert_eq!(rank(&info(&three[..2], HeightMode::Unknown)), 4);
    assert_eq!(rank(&info(&three[..2], HeightMode::Ground)), 5);
    assert_eq!(rank(&info(&three, HeightMode::Unknown)), 6);
}

/// The session's solve is the old one unless `ctrl` is set.
#[test]
fn session_keeps_the_old_solve_by_default() {
    let t = range();
    let control = points(&[(250.0, 40.0), (800.0, 200.0), (1350.0, 90.0), (600.0, 100.0)]);
    let prior = prior_at([40.0, -30.0, 5.0], [15.0, 2.0, 1.0]);
    let p = PosePrior {
        lat: prior.position.lat,
        lon: prior.position.lon,
        alt: Some(prior.position.alt),
        alt_datum: Default::default(),
        yaw_deg: prior.orientation.yaw,
        pitch_deg: prior.orientation.pitch,
        roll_deg: prior.orientation.roll,
        sigma: PoseSigma::default(),
    };
    let corr: Vec<_> = control
        .iter()
        .map(|c| monoplot::Correspondence::PixelToLonLatAlt {
            px: c.px,
            lon: c.world.lon,
            lat: c.world.lat,
            alt: c.world.alt,
            map_sigma_m: c.map_sigma_m,
            map_ellipse: None,
        })
        .collect();
    let session = |ctrl: Option<CtrlOptions>| {
        let mut s = Session::new(
            t.clone(),
            prior.intrinsics,
            W,
            H,
            p,
            &ZeroGeoid,
            SessionOptions { ctrl, ..SessionOptions::default() },
        )
        .unwrap();
        s.add_correspondences(&corr);
        s
    };
    let mut old = session(None);
    let a = old.solve().unwrap().clone();
    assert!(old.ctrl_result().is_none());
    let direct = solve(
        &SolveInput {
            prior: old.prior_camera(),
            sigma: PoseSigma::default(),
            control: &control,
            skyline: &[],
            panorama: None,
        },
        None,
        &SolveOptions { position: PositionMode::Auto, ..SolveOptions::default() },
    );
    assert_eq!(a.camera.position, direct.camera.position);
    assert_eq!(a.camera.orientation, direct.camera.orientation);

    let mut new = session(Some(CtrlOptions::default()));
    let b = new.solve().unwrap().clone();
    assert!(new.ctrl_result().is_some());
    assert!(errors(&b.camera, &truth()).0 < 0.5);
    let s = new.suggest_control_point().expect("a suggestion");
    assert!(s.sigma_after_m <= s.sigma_before_m);
}

/// Four noise-free points over-determine the pose: the solve is exact even though the
/// prior (20 m and 2° off, within its σ) is consistent with them and would pull a
/// Bayesian blend.
#[test]
fn over_determined_noise_free_points_are_exact() {
    let t = range();
    let control = points(&[(250.0, 40.0), (800.0, 200.0), (1350.0, 90.0), (600.0, 100.0)]);
    let prior = prior_at([12.0, -16.0, 5.0], [2.0, 1.0, -0.5]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let r = solve_ctrl(&input(&prior, &control, &[], &h, &so, &t), &CtrlOptions::default()).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("{:?} kept {:?} + {}", (dh, dz, dor), r.priors_kept, r.position_priors_kept);
    assert!(dh < 1e-3 && dz < 1e-3 && dor < 1e-5, "{dh} m, {dz} m, {dor}°");
    assert_eq!(r.position_priors_kept, 0);
    assert_eq!(r.priors_kept, [false; 4]);
}

/// Which solve runs follows the number of points and what else is known.
#[test]
fn options_follow_the_number_of_points() {
    let height = |n, sky, h| options_for(n, sky, h).map(|o| o.height);
    for h in [None, Some(HeightMode::Ground)] {
        assert_eq!(height(1, true, h), None);
        assert_eq!(height(2, false, h), None);
        assert_eq!(height(2, true, h), Some(HeightMode::Ground));
    }
    assert_eq!(height(2, true, Some(HeightMode::Unknown)), None);
    assert_eq!(height(2, true, Some(HeightMode::Prior)), Some(HeightMode::Prior));
    assert_eq!(height(3, false, None), Some(HeightMode::Unknown));
    assert_eq!(height(3, true, Some(HeightMode::Ground)), Some(HeightMode::Ground));
}

/// Seven points each moved 20 m on the map, plus one pixel blunder: the leave-one-out
/// estimate of the map σ leaves the blunder out, so it reads the map error rather than the
/// blunder (every set with the blunder in reads the 1000 m cap), and the rerun with it keeps
/// the moved points. The moves are 14 m per axis; on this steep terrain some act beyond the
/// linear map term, so the estimate comes out larger.
#[test]
fn map_sigma_estimate_leaves_a_blunder_out() {
    let t = range();
    let exact = points(&[
        (200.0, 30.0),
        (500.0, 250.0),
        (800.0, 80.0),
        (1100.0, 120.0),
        (1400.0, 50.0),
        (650.0, 120.0),
        (950.0, 180.0),
        (350.0, 150.0),
    ]);
    assert_eq!(exact.len(), 8);
    let mut control: Vec<ControlPoint> = exact
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let a = i as f64 * 2.4;
            let q = geo_util::EnuFrame::new(c.world).enu_to_geodetic(&Vector3::new(20.0 * a.cos(), 20.0 * a.sin(), 0.0));
            let world = geo_util::LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap());
            ControlPoint { world, ..*c }
        })
        .collect();
    control[0].px[0] += 300.0;
    let prior = prior_at([150.0, -100.0, 0.0], [5.0, 1.0, 0.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Unknown,
        ..CtrlOptions::default()
    };
    let r = solve_ctrl(&input(&prior, &control, &[], &h, &so, &t), &opts).unwrap();
    let (dh, dz, dor) = errors(&r.solved.camera, &truth());
    println!("extra {:.1} m, {:?}, inliers {:?}", r.extra_map_sigma_m, (dh, dz, dor), r.solved.quality.inliers);
    assert!((8.0..60.0).contains(&r.extra_map_sigma_m), "{}", r.extra_map_sigma_m);
    assert!(!r.solved.quality.inliers[0]);
    assert!(dh < 60.0, "{dh} m");
}

/// Eight points each moved 100 m on the map, each along its own bearing, as a point paired
/// with the wrong sample along a ridge is. With a round 5 m map σ the moves bias the pose;
/// with a map ellipse long along each point's move (the ridge) and 5 m across it, the
/// solve takes only the across-ridge information and recovers the pose.
#[test]
fn map_ellipse_discounts_moves_along_the_ridge() {
    let t = range();
    let exact = points(&[
        (150.0, 100.0),
        (350.0, 200.0),
        (550.0, 250.0),
        (750.0, 200.0),
        (950.0, 130.0),
        (1150.0, 70.0),
        (1300.0, 40.0),
        (1300.0, 100.0),
    ]);
    assert_eq!(exact.len(), 8);
    let moved = |ellipse: bool| -> Vec<ControlPoint> {
        exact
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let bearing = i as f64 * 137.5;
                let (s, co) = bearing.to_radians().sin_cos();
                let q = geo_util::EnuFrame::new(c.world).enu_to_geodetic(&Vector3::new(100.0 * s, 100.0 * co, 0.0));
                let world = geo_util::LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap());
                let map_ellipse = ellipse.then_some(MapEllipse {
                    sigma_along_m: 200.0,
                    sigma_across_m: 5.0,
                    bearing_deg: bearing,
                });
                ControlPoint { world, map_sigma_m: 5.0, map_ellipse, ..*c }
            })
            .collect()
    };
    let prior = prior_at([150.0, -100.0, 0.0], [5.0, 1.0, 0.0]);
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Unknown,
        estimate_map_sigma: false,
        ..CtrlOptions::default()
    };
    let solve_with = |ellipse: bool| {
        let control = moved(ellipse);
        let r = solve_ctrl(&input(&prior, &control, &[], &h, &so, &t), &opts).unwrap();
        let e = errors(&r.solved.camera, &truth());
        println!("ellipse {ellipse}: {e:?}, weakest {:.1} m, inliers {:?}", r.weakest.sigma_m, r.solved.quality.inliers);
        (e, r.weakest.sigma_m)
    };
    let ((round_dh, _, _), _) = solve_with(false);
    let ((dh, dz, dor), sigma) = solve_with(true);
    assert!(round_dh > 200.0, "round {round_dh} m");
    // Within the solve's own σ (the points, 2-6 km away, fix the position only to tens of
    // metres once the along-ridge information is discounted).
    assert!(dh < 2.0 * sigma && dh < 0.25 * round_dh, "{dh} m, σ {sigma} m, round {round_dh} m");
    assert!(dz < 5.0 && dor < 0.5, "{dz} m, {dor}°");
}

#[test]
fn map_ellipse_covariance_follows_the_bearing() {
    let e = MapEllipse {
        sigma_along_m: 200.0,
        sigma_across_m: 10.0,
        bearing_deg: 90.0,
    };
    let c = e.cov_en();
    assert!((c[(0, 0)] - 40000.0).abs() < 1e-6 && (c[(1, 1)] - 100.0).abs() < 1e-6 && c[(0, 1)].abs() < 1e-6);
    let c = MapEllipse { bearing_deg: 45.0, ..e }.cov_en();
    assert!((c[(0, 1)] - 0.5 * (40000.0 - 100.0)).abs() < 1e-6, "{c}");
    let p = ControlPoint { map_ellipse: Some(e), ..points(&[(950.0, 130.0)])[0] };
    assert_eq!(p.map_sigma_max_m(), 200.0);
    let w = p.widened(30.0, 0.0).map_ellipse.unwrap();
    assert!((w.sigma_across_m - 10f64.hypot(30.0)).abs() < 1e-9);
}


/// The panorama at `cam` and its ridge runs within 12 km.
fn ridge_runs_at(cam: &Camera) -> (Panorama, Vec<Vec<RidgePoint>>) {
    let pano = Panorama::render(&range(), cam.position, cam.refraction_k, &HorizonOptions::for_camera(cam));
    let runs = pano.ridge_runs(12_000.0, 0.08, 8.0 / cam.intrinsics.fy, 5);
    (pano, runs)
}

/// Near-ridge hints from a prior 300 m off: each ridge drawn at the prior is dragged onto
/// the photo edge nearest it in the image (as a user would). The ridge's world points stay
/// fixed; at each solved pose they are projected again and re-paired with the stroke by
/// column (ICP), and the solve with them and the skyline converges near the truth.
#[test]
fn ridge_hints_pull_an_offset_prior_back() {
    let t = range();
    let prior = prior_at([300.0, -200.0, 0.0], [1.0, 0.5, 0.0]);
    let (tp, truns) = ridge_runs_at(&truth());
    let edges: Vec<Vec<RidgeSample>> = truns
        .iter()
        .map(|r| ridge_samples(&truth(), &tp, r))
        .filter(|s| s.len() >= 5)
        .collect();
    let (pano, runs) = ridge_runs_at(&prior);
    // The drag: each drawn run with the edge nearest it (mean |dy| over shared columns).
    let mut hints: Vec<RidgeHint> = Vec::new();
    for run in &runs {
        let d = ridge_samples(&prior, &pano, run);
        let fit = |e: &Vec<RidgeSample>| {
            let dys: Vec<f64> = d
                .iter()
                .filter_map(|s| {
                    e.iter()
                        .filter(|q| (q.px[0] - s.px[0]).abs() < 6.0)
                        .map(|q| (q.px[1] - s.px[1]).abs())
                        .min_by(f64::total_cmp)
                })
                .collect();
            (dys.len() >= 3).then(|| dys.iter().sum::<f64>() / dys.len() as f64)
        };
        if let Some((e, _)) = edges
            .iter()
            .filter_map(|e| fit(e).map(|f| (e, f)))
            .filter(|&(_, f)| f < 60.0)
            .min_by(|a, b| a.1.total_cmp(&b.1))
        {
            hints.push(RidgeHint {
                ridge: ridge_world_points(&pano, run),
                stroke: e.iter().map(|s| s.px).collect(),
            });
        }
    }
    let sky = skyline();
    let (h, so) = (HorizonOptions::default(), SolveOptions::default());
    let opts = CtrlOptions {
        height: HeightMode::Ground,
        ..CtrlOptions::default()
    };
    let mut sky_only = input(&prior, &[], &sky, &h, &so, &t);
    sky_only.sigma.horizontal_m = 1000.0;
    let e0 = solve_ctrl(&sky_only, &opts).map(|r| errors(&r.solved.camera, &truth()));
    println!("{} hints; skyline only {e0:?}", hints.len());
    let ropts = RidgeHintOptions::default();
    // Pairing once at the prior is not enough: the ridge's curvature stays in the pairs.
    let once = hint_control_points(&prior, &hints, &ropts);
    let mut once_in = input(&prior, &once, &sky, &h, &so, &t);
    once_in.sigma.horizontal_m = 1000.0;
    let e1 = solve_ctrl(&once_in, &opts).map(|r| errors(&r.solved.camera, &truth()));
    let s = solve_with_ridges(&sky_only, &prior, &hints, &ropts, &opts).unwrap();
    let r = &s.result;
    let e = errors(&r.solved.camera, &truth());
    println!("paired once {e1:?}; re-paired {e:?}, {} ridge points, {} rounds, weakest {:.1} m", s.control.len(), s.rounds, r.weakest.sigma_m);
    assert!(hints.len() >= 2);
    assert!(e.0 < 15.0, "{e:?}");
    assert!(s.converged && s.fits.len() == hints.len());
}
