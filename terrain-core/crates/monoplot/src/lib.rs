//! Photo monoplotting: camera model, horizon rendering, pose solving and
//! projection of geographic geometry into a photo.

pub mod altitude;
pub mod camera;
pub mod horizon;
pub mod lm;
pub mod location;
pub mod pose_profile;
pub mod profile;
mod par;
pub mod project;
pub mod session;
pub mod solve;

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
}
