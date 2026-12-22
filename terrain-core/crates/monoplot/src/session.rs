//! Stateful solve/refine/project loop for the interactive alignment UI.

use crate::altitude::{self, AltitudeInput, AltitudeOptions, AltitudeResult};
use crate::camera::{Camera, Intrinsics, Orientation};
use crate::ctrl::{self, CtrlInput, CtrlOptions, CtrlResult, Suggestion};
use crate::ctrl1::{self, Ctrl1Input, Ctrl1Options, Ctrl1Result};
use crate::horizon::{self, HorizonOptions, Panorama};
use crate::location::{self, LocationOptions, LocationResult};
use crate::project::{self, LineOptions, Occlusion, ProjectOptions, Projected, ScreenRun};
use crate::ridgehint::{self, RidgeHint, RidgeHintOptions, RidgeSolve};
use crate::solve::{
    self, ControlPoint, Correspondence, PosePrior, PositionMode, SolveInput, SolveOptions,
    SolvedCamera,
};
use crate::MonoplotError;
use geo_util::{GeoidModel, LonLatAlt, DEFAULT_REFRACTION_K};
use std::collections::HashMap;
use std::sync::Arc;
use terrain::Terrain;

/// Re-render the occlusion panorama once the camera moves further than this (m).
const PANORAMA_MOVE_TOLERANCE_M: f64 = 2.0;

#[derive(Debug, Clone, Copy)]
pub struct SessionOptions {
    /// Camera height above the DEM when the prior has no altitude (m).
    pub eye_height_m: f64,
    pub refraction_k: f64,
    pub horizon: HorizonOptions,
    pub solve: SolveOptions,
    pub project: ProjectOptions,
    /// Solve with [`ctrl::solve_ctrl`] (free parameters and priors following the
    /// information; docs/methods.md §5) instead of [`solve::solve`]. `None` (the
    /// default) keeps the old solve.
    pub ctrl: Option<CtrlOptions>,
    /// Near-ridge hints (used with [`SessionOptions::ctrl`] only).
    pub ridge: RidgeHintOptions,
}

impl Default for SessionOptions {
    fn default() -> Self {
        Self {
            eye_height_m: 1.6,
            refraction_k: DEFAULT_REFRACTION_K,
            horizon: HorizonOptions::default(),
            solve: SolveOptions::default(),
            project: ProjectOptions::default(),
            ctrl: None,
            ridge: RidgeHintOptions::default(),
        }
    }
}

/// Holds the terrain, the prior, the horizon panoramas and the latest solution
/// so that refinement steps stay cheap.
pub struct Session {
    terrain: Arc<Terrain>,
    pub opts: SessionOptions,
    prior: PosePrior,
    prior_camera: Camera,
    skyline: Vec<[f64; 2]>,
    correspondences: Vec<Correspondence>,
    ridge_hints: Vec<RidgeHint>,
    /// Where the ridge hints are paired first (the pose the ridges are shown at).
    ridge_camera: Option<Camera>,
    /// The last solve with ridge hints.
    ridge_solve: Option<RidgeSolve>,
    prior_panorama: Option<Arc<Panorama>>,
    camera_panorama: Option<Arc<Panorama>>,
    solution: Option<SolvedCamera>,
    /// Diagnostics of the last solve with [`SessionOptions::ctrl`].
    ctrl_result: Option<CtrlResult>,
    models: HashMap<u64, Camera>,
    next_model_id: u64,
}

impl Session {
    pub fn new(
        terrain: Arc<Terrain>,
        intrinsics: Intrinsics,
        width: u32,
        height: u32,
        prior: PosePrior,
        geoid: &dyn GeoidModel,
        opts: SessionOptions,
    ) -> Result<Self, MonoplotError> {
        let alt = match prior.alt {
            Some(a) => geoid.to_orthometric(prior.lon, prior.lat, a, prior.alt_datum),
            None => {
                terrain
                    .elevation(prior.lon, prior.lat)
                    .ok_or(MonoplotError::NoTerrain(prior.lon, prior.lat))?
                    + opts.eye_height_m
            }
        };
        let prior_camera = Camera::with_refraction(
            LonLatAlt::new(prior.lon, prior.lat, alt),
            Orientation::new(prior.yaw_deg, prior.pitch_deg, prior.roll_deg),
            intrinsics,
            width,
            height,
            opts.refraction_k,
        );
        Ok(Self {
            terrain,
            opts,
            prior,
            prior_camera,
            skyline: Vec::new(),
            correspondences: Vec::new(),
            ridge_hints: Vec::new(),
            ridge_camera: None,
            ridge_solve: None,
            prior_panorama: None,
            camera_panorama: None,
            solution: None,
            ctrl_result: None,
            models: HashMap::new(),
            next_model_id: 1,
        })
    }

    pub fn terrain(&self) -> &Arc<Terrain> {
        &self.terrain
    }

    pub fn prior(&self) -> &PosePrior {
        &self.prior
    }

    pub fn prior_camera(&self) -> &Camera {
        &self.prior_camera
    }

    pub fn solution(&self) -> Option<&SolvedCamera> {
        self.solution.as_ref()
    }

    /// The solved camera, or the prior camera before any solve.
    pub fn camera(&self) -> &Camera {
        self.solution
            .as_ref()
            .map_or(&self.prior_camera, |s| &s.camera)
    }

    pub fn correspondences(&self) -> &[Correspondence] {
        &self.correspondences
    }

    /// Sets the near-ridge hints, used by solves with [`SessionOptions::ctrl`] (see
    /// [`ridgehint::solve_with_ridges`]). They are paired first at `camera` (the pose the
    /// ridges are shown at), else at the solve's start or the prior.
    pub fn set_ridge_hints(&mut self, hints: Vec<RidgeHint>, camera: Option<Camera>) {
        self.ridge_hints = hints;
        self.ridge_camera = camera;
    }

    /// The ridge hints' control points as the last solve paired them.
    pub fn ridge_control(&self) -> &[ControlPoint] {
        self.ridge_solve.as_ref().map_or(&[], |r| &r.control)
    }

    /// The last solve with ridge hints: how each fits and whether the pairing converged.
    pub fn ridge_solve(&self) -> Option<&RidgeSolve> {
        self.ridge_solve.as_ref()
    }

    /// Sets the photo skyline (pixel points, e.g. from a sky mask).
    pub fn set_skyline(&mut self, points: Vec<[f64; 2]>) {
        self.skyline = points;
    }

    /// The session's horizon options with the reach raised for `cam`'s height above the
    /// ground.
    fn horizon_for(&self, cam: &Camera) -> HorizonOptions {
        let p = cam.position;
        let agl = self
            .terrain
            .elevation(p.lon, p.lat)
            .map_or(0.0, |g| p.alt - g);
        self.opts.horizon.reach_for_height(agl)
    }

    /// Azimuth sector the solve may look at: the prior view widened by the
    /// yaw search window (full circle for wide searches).
    fn solve_sector(&self) -> Option<(f64, f64)> {
        let search = self.opts.solve.yaw_search_deg + 3.0;
        if search >= 180.0 {
            return None;
        }
        horizon::camera_sector(&self.prior_camera, search.to_radians())
    }

    /// Skyline-only panorama (see [`crate::skyline_fast`]) from the prior position covering
    /// the solve's search sector (rendered on first use): the solve reads only the skyline.
    pub fn prior_panorama(&mut self) -> Arc<Panorama> {
        let sector = self.solve_sector();
        if let Some(p) = self.prior_panorama.as_ref().filter(|p| p.covers(sector)) {
            return p.clone();
        }
        let opts = HorizonOptions {
            sector,
            ..self.horizon_for(&self.prior_camera)
        };
        let p = Arc::new(crate::skyline_fast::render_skyline(
            &self.terrain,
            self.prior_camera.position,
            self.opts.refraction_k,
            &opts,
        ));
        self.prior_panorama = Some(p.clone());
        p
    }

    /// Panorama from the current camera position covering its view, for
    /// occlusion tests.
    pub fn camera_panorama(&mut self) -> Arc<Panorama> {
        let pos = self.camera().position;
        let sector = horizon::camera_sector(self.camera(), 3f64.to_radians());
        let usable = |p: &Panorama| {
            let o = p.origin();
            p.covers(sector)
                && self.camera().frame().geodetic_to_enu(o).norm() <= PANORAMA_MOVE_TOLERANCE_M
        };
        if let Some(p) = self.camera_panorama.as_ref().filter(|p| usable(p)) {
            return p.clone();
        }
        let opts = HorizonOptions {
            sector,
            ..self.horizon_for(self.camera())
        };
        let p = Arc::new(Panorama::render(
            &self.terrain,
            pos,
            self.opts.refraction_k,
            &opts,
        ));
        self.camera_panorama = Some(p.clone());
        p
    }

    /// Registers a rendered model camera so the UI can submit
    /// [`Correspondence::PixelToModelPixel`] against it.
    pub fn register_model(&mut self, cam: Camera) -> u64 {
        let id = self.next_model_id;
        self.next_model_id += 1;
        self.models.insert(id, cam);
        id
    }

    /// Registers the current camera as a model pose.
    pub fn snapshot_model(&mut self) -> u64 {
        self.register_model(self.camera().clone())
    }

    fn resolve(&self, c: &Correspondence) -> Result<ControlPoint, MonoplotError> {
        match *c {
            Correspondence::PixelToLonLat {
                px,
                lon,
                lat,
                map_sigma_m,
                map_ellipse,
            } => {
                let alt = self
                    .terrain
                    .elevation(lon, lat)
                    .ok_or(MonoplotError::NoTerrain(lon, lat))?;
                Ok(ControlPoint {
                    px,
                    world: LonLatAlt::new(lon, lat, alt),
                    map_sigma_m,
                    map_ellipse,
                })
            }
            Correspondence::PixelToLonLatAlt {
                px,
                lon,
                lat,
                alt,
                map_sigma_m,
                map_ellipse,
            } => Ok(ControlPoint {
                px,
                world: LonLatAlt::new(lon, lat, alt),
                map_sigma_m,
                map_ellipse,
            }),
            Correspondence::PixelToModelPixel {
                photo_px,
                model_px,
                model_pose_id,
            } => {
                let cam = self
                    .models
                    .get(&model_pose_id)
                    .ok_or(MonoplotError::UnknownModel(model_pose_id))?;
                let world =
                    project::unproject(cam, &self.terrain, model_px, &self.opts.project.ray)
                        .ok_or(MonoplotError::NoTerrainHit(model_px))?;
                Ok(ControlPoint {
                    px: photo_px,
                    world,
                    map_sigma_m: 0.0,
                    map_ellipse: None,
                })
            }
        }
    }

    fn run_solve(&mut self, start: Option<Camera>) -> Result<&SolvedCamera, MonoplotError> {
        let control = self
            .correspondences
            .iter()
            .map(|c| self.resolve(c))
            .collect::<Result<Vec<_>, _>>()?;
        if let Some(copts) = self.opts.ctrl {
            let input = CtrlInput {
                terrain: &self.terrain,
                prior: &self.prior_camera,
                sigma: self.prior.sigma,
                control: &control,
                skyline: &self.skyline,
                horizon: &self.opts.horizon,
                solve: &self.opts.solve,
                starts: &[],
            };
            let result = if self.ridge_hints.is_empty() {
                let starts: Vec<Camera> = start.into_iter().collect();
                self.ridge_solve = None;
                ctrl::solve_ctrl(&CtrlInput { starts: &starts, ..input }, &copts)?
            } else {
                let drawn = self
                    .ridge_camera
                    .clone()
                    .or(start)
                    .unwrap_or_else(|| self.prior_camera.clone());
                let r =
                    ridgehint::solve_with_ridges(&input, &drawn, &self.ridge_hints, &self.opts.ridge, &copts)?;
                self.ridge_solve.insert(r).result.clone()
            };
            let solved = result.solved.clone();
            self.ctrl_result = Some(result);
            return Ok(self.solution.insert(solved));
        }
        let pano = (!self.skyline.is_empty()).then(|| self.prior_panorama());
        let input = SolveInput {
            prior: &self.prior_camera,
            sigma: self.prior.sigma,
            control: &control,
            skyline: &self.skyline,
            panorama: pano.as_deref(),
        };
        let solved = solve::solve(&input, start.as_ref(), &self.opts.solve);
        Ok(self.solution.insert(solved))
    }

    /// Full solve from the prior (with global initialisation).
    pub fn solve(&mut self) -> Result<&SolvedCamera, MonoplotError> {
        self.run_solve(None)
    }

    /// Solves from `start`; with [`SessionOptions::ctrl`] and its
    /// [`CtrlOptions::only_starts`], only polishes it.
    pub fn solve_from(&mut self, start: Camera) -> Result<&SolvedCamera, MonoplotError> {
        self.run_solve(Some(start))
    }

    /// Adds correspondences without solving.
    pub fn add_correspondences(&mut self, new: &[Correspondence]) {
        self.correspondences.extend_from_slice(new);
    }

    /// Adds correspondences and re-solves starting from the last solution.
    pub fn refine(&mut self, new: &[Correspondence]) -> Result<&SolvedCamera, MonoplotError> {
        self.add_correspondences(new);
        let start = self.solution.as_ref().map(|s| s.camera.clone());
        self.run_solve(start)
    }

    /// Solves with the camera height searched rather than taken from the prior (see
    /// [`altitude::search_altitude`]), and keeps the result as the solution. The prior's
    /// altitude, when given, is one of the starting heights.
    pub fn search_altitude(
        &mut self,
        opts: &AltitudeOptions,
    ) -> Result<AltitudeResult, MonoplotError> {
        let control = self
            .correspondences
            .iter()
            .map(|c| self.resolve(c))
            .collect::<Result<Vec<_>, _>>()?;
        let mut opts = opts.clone();
        if self.prior.alt.is_some() {
            opts.extra_alts.push(self.prior_camera.position.alt);
        }
        let result = altitude::search_altitude(
            &AltitudeInput {
                terrain: &self.terrain,
                prior: &self.prior_camera,
                sigma: self.prior.sigma,
                control: &control,
                skyline: &self.skyline,
                horizon: &self.opts.horizon,
                solve: &self.opts.solve,
                gps: opts.gps,
            },
            &opts,
        )?;
        self.solution = Some(result.solved.clone());
        Ok(result)
    }

    /// Solves with the camera position searched within a radius of the prior (see
    /// [`location::search_location`]), and keeps the result as the solution.
    pub fn search_location(
        &mut self,
        opts: &LocationOptions,
    ) -> Result<LocationResult, MonoplotError> {
        let control = self
            .correspondences
            .iter()
            .map(|c| self.resolve(c))
            .collect::<Result<Vec<_>, _>>()?;
        let result = location::search_location(
            &AltitudeInput {
                terrain: &self.terrain,
                prior: &self.prior_camera,
                sigma: self.prior.sigma,
                control: &control,
                skyline: &self.skyline,
                horizon: &self.opts.horizon,
                solve: &self.opts.solve,
                gps: opts.gps,
            },
            opts,
        )?;
        self.solution = Some(result.solved.clone());
        Ok(result)
    }

    /// Searches the position within `opts.radius_m` with the one or two control points in
    /// the search from the start (see [`ctrl1::search_ctrl1`]), and keeps the best place as the
    /// solution. Its quality and covariance are evaluated at that place without moving it.
    pub fn search_ctrl1(&mut self, opts: &Ctrl1Options) -> Result<Ctrl1Result, MonoplotError> {
        if !(1..=2).contains(&self.correspondences.len()) {
            return Err(MonoplotError::ControlPointCount(self.correspondences.len()));
        }
        let points = self
            .correspondences
            .iter()
            .map(|c| self.resolve(c))
            .collect::<Result<Vec<_>, _>>()?;
        let result = ctrl1::search_ctrl1(
            &Ctrl1Input {
                terrain: &self.terrain,
                prior: &self.prior_camera,
                sigma: self.prior.sigma,
                points: &points,
                skyline: &self.skyline,
                horizon: &self.opts.horizon,
                solve: &self.opts.solve,
            },
            opts,
        )?;
        let best = result.places[0].camera.clone();
        let pano = Arc::new(Panorama::render(
            &self.terrain,
            best.position,
            self.opts.refraction_k,
            &HorizonOptions {
                sector: horizon::camera_sector(&best, 3f64.to_radians()),
                ..self.horizon_for(&best)
            },
        ));
        let mut solve_opts = self.opts.solve;
        solve_opts.position = PositionMode::Free;
        solve_opts.lm.max_iters = 0;
        let solved = solve::solve(
            &SolveInput {
                prior: &self.prior_camera,
                sigma: self.prior.sigma,
                control: &points,
                skyline: &self.skyline,
                panorama: Some(&pano),
            },
            Some(&best),
            &solve_opts,
        );
        self.camera_panorama = Some(pano);
        self.ctrl_result = None;
        self.solution = Some(solved);
        Ok(result)
    }

    /// Each control point's reprojection error (px) at the current solution, and the error
    /// its click and map σ allow (px, the larger axis; the point search's model): an error
    /// many times that means the pose disagrees with the point.
    pub fn point_misfits(&self) -> Vec<(f64, f64)> {
        let Some(s) = &self.solution else { return Vec::new() };
        let cam = &s.camera;
        let opts = Ctrl1Options::default();
        self.correspondences
            .iter()
            .filter_map(|c| self.resolve(c).ok())
            .map(|p| {
                let d = cam.apparent_enu(p.world).norm();
                let (su, sv) = ctrl1::point_sigma(&opts, p.map_sigma_max_m(), cam.intrinsics.fy, d);
                let e = cam.project(p.world).map_or(f64::INFINITY, |q| (q[0] - p.px[0]).hypot(q[1] - p.px[1]));
                (e, su.max(sv))
            })
            .collect()
    }

    /// Diagnostics of the last solve with [`SessionOptions::ctrl`]: the source of the pose,
    /// data-only and posterior σ, the weakest position direction and the priors kept.
    pub fn ctrl_result(&self) -> Option<&CtrlResult> {
        self.ctrl_result.as_ref()
    }

    /// Where one more control point would shrink the largest position uncertainty most
    /// (after a solve with [`SessionOptions::ctrl`]).
    pub fn suggest_control_point(&self) -> Option<Suggestion> {
        let r = self.ctrl_result.as_ref()?;
        ctrl::suggest_point(
            &r.solved.camera,
            &self.terrain,
            &r.information,
            self.opts.solve.pixel_sigma,
            self.opts.ctrl.map_or(0.0, |c| c.map_sigma_m),
        )
    }

    /// Removes all correspondences (the solution is kept).
    pub fn clear_correspondences(&mut self) {
        self.correspondences.clear();
    }

    /// Projects points with panorama-based occlusion and, once solved,
    /// per-point pixel uncertainty.
    pub fn project_points(&mut self, pts: &[LonLatAlt]) -> Vec<Projected> {
        let pano = self.camera_panorama();
        let cam = self.camera();
        let mut out =
            project::project_points(cam, pts, Occlusion::Panorama(&pano), &self.opts.project);
        if let Some(sol) = &self.solution {
            for (p, q) in out.iter_mut().zip(pts) {
                if p.visibility != project::Visibility::BehindCamera {
                    p.sigma_px = project::pixel_sigma(cam, &sol.covariance, *q);
                }
            }
        }
        out
    }

    pub fn project_lines(
        &mut self,
        lines: &[Vec<LonLatAlt>],
        line_opts: &LineOptions,
    ) -> Vec<Vec<ScreenRun>> {
        let pano = self.camera_panorama();
        let cam = self.camera();
        lines
            .iter()
            .map(|l| {
                project::project_line(
                    cam,
                    &self.terrain,
                    l,
                    Occlusion::Panorama(&pano),
                    &self.opts.project,
                    line_opts,
                )
            })
            .collect()
    }

    pub fn unproject(&self, px: [f64; 2]) -> Option<LonLatAlt> {
        project::unproject(self.camera(), &self.terrain, px, &self.opts.project.ray)
    }
}
