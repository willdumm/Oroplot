//! Photo monoplotting: camera model, horizon rendering, pose solving and
//! projection of geographic geometry into a photo.

pub mod altitude;
pub mod anneal;
pub mod autocp;
pub mod camera;
pub mod combo;
pub mod ctrl;
pub mod ctrl1;
pub mod ctrl1m;
pub mod heightpano;
pub mod dense;
pub mod fingerprint;
pub mod horizon;
pub mod lake;
pub mod lake_region;
pub mod lm;
pub mod location;
mod par;
pub mod peaks;
pub mod project;
pub mod session;
pub mod skyline_fast;
pub mod solve;
pub mod vote;

pub use camera::{Camera, CameraParams, Distortion, Intrinsics, Orientation};
pub use horizon::{HorizonOptions, Panorama, RidgePoint};
pub use project::{LineOptions, Occlusion, ProjectOptions, Projected, ScreenRun, Visibility};
pub use session::{Session, SessionOptions};
pub use solve::{
    ControlPoint, Correspondence, PosePrior, PoseSigma, PositionMode, SolveOptions, SolveQuality,
    SolvedCamera,
};

#[derive(Debug, thiserror::Error)]
pub enum MonoplotError {
    #[error("no terrain data at lon {0}, lat {1}")]
    NoTerrain(f64, f64),
    #[error("unknown model pose id {0}")]
    UnknownModel(u64),
    #[error("model pixel {0:?} does not hit terrain")]
    NoTerrainHit([f64; 2]),
    #[error("the point search needs one or two control points, not {0}")]
    ControlPointCount(usize),
}
