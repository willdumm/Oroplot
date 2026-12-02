//! Pinhole camera with Brown–Conrady distortion, posed in a local ENU frame.
//!
//! Camera axes follow OpenCV: x right, y down, z forward. Orientation is
//! yaw (clockwise from true north), pitch (up positive) and roll (positive
//! turns the camera clockwise as seen from behind, so the horizon tilts
//! counter-clockwise in the image).

use geo_util::{
    azimuth_radius, refraction_lift, EnuFrame, LocalSphere, LonLatAlt, DEFAULT_REFRACTION_K,
};
use nalgebra::{Matrix2, Matrix3, Vector3};
use serde::{Deserialize, Serialize};

/// Brown–Conrady coefficients in the OpenCV convention.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Distortion {
    pub k1: f64,
    pub k2: f64,
    pub p1: f64,
    pub p2: f64,
    #[serde(default)]
    pub k3: f64,
}

impl Distortion {
    pub fn is_zero(&self) -> bool {
        *self == Self::default()
    }

    pub fn distort(&self, x: f64, y: f64) -> (f64, f64) {
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (self.k1 + r2 * (self.k2 + r2 * self.k3));
        (
            x * radial + 2.0 * self.p1 * x * y + self.p2 * (r2 + 2.0 * x * x),
            y * radial + self.p1 * (r2 + 2.0 * y * y) + 2.0 * self.p2 * x * y,
        )
    }

    /// Jacobian of [`Self::distort`] at `(x, y)`, rows (xd, yd).
    pub fn distort_jacobian(&self, x: f64, y: f64) -> Matrix2<f64> {
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (self.k1 + r2 * (self.k2 + r2 * self.k3));
        let dr = self.k1 + r2 * (2.0 * self.k2 + 3.0 * r2 * self.k3);
        let (p1, p2) = (self.p1, self.p2);
        Matrix2::new(
            radial + 2.0 * x * x * dr + 2.0 * p1 * y + 6.0 * p2 * x,
            2.0 * x * y * dr + 2.0 * p1 * x + 2.0 * p2 * y,
            2.0 * x * y * dr + 2.0 * p1 * x + 2.0 * p2 * y,
            radial + 2.0 * y * y * dr + 6.0 * p1 * y + 2.0 * p2 * x,
        )
    }

    /// Inverts [`Self::distort`] by fixed-point iteration (as OpenCV does).
    pub fn undistort(&self, xd: f64, yd: f64) -> (f64, f64) {
        if self.is_zero() {
            return (xd, yd);
        }
        let (mut x, mut y) = (xd, yd);
        for _ in 0..30 {
            let r2 = x * x + y * y;
            let radial = 1.0 + r2 * (self.k1 + r2 * (self.k2 + r2 * self.k3));
            let dx = 2.0 * self.p1 * x * y + self.p2 * (r2 + 2.0 * x * x);
            let dy = self.p1 * (r2 + 2.0 * y * y) + 2.0 * self.p2 * x * y;
            let (nx, ny) = ((xd - dx) / radial, (yd - dy) / radial);
            let done = (nx - x).abs() < 1e-14 && (ny - y).abs() < 1e-14;
            (x, y) = (nx, ny);
            if done {
                break;
            }
        }
        (x, y)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    #[serde(default)]
    pub distortion: Distortion,
    /// Allow the solver to refine the focal length (e.g. when EXIF-derived).
    #[serde(default)]
    pub refine_focal: bool,
}

impl Intrinsics {
    pub fn pinhole(fx: f64, fy: f64, cx: f64, cy: f64) -> Self {
        Self {
            fx,
            fy,
            cx,
            cy,
            distortion: Distortion::default(),
            refine_focal: false,
        }
    }

    /// From a 35 mm-equivalent focal length (defined on the 43.27 mm diagonal),
    /// with the principal point at the image centre. The image is its own frame; see
    /// [`Self::from_35mm_equivalent_of_frame`] when the EXIF names another one.
    pub fn from_35mm_equivalent(f35: f64, width: u32, height: u32) -> Self {
        Self::from_35mm_equivalent_of_frame(f35, width, height, None)
    }

    /// From a 35 mm-equivalent focal length that refers to a recorded `frame` (w, h px)
    /// other than this `width` x `height` image. Phones keep the sensor's equivalent and
    /// EXIF pixel dimensions on stills cropped to 16:9, and editors crop or resize
    /// without updating either. The image is taken to be a centred crop of the frame,
    /// scaled so that it spans the frame along one axis; a frame given in the other
    /// orientation (before EXIF rotation) is turned to match. `None`, or a frame with a
    /// zero side, means the image is the frame.
    pub fn from_35mm_equivalent_of_frame(
        f35: f64,
        width: u32,
        height: u32,
        frame: Option<(u32, u32)>,
    ) -> Self {
        let (fw, fh, scale) = frame_fit(width, height, frame);
        let f = f35 * fw.hypot(fh) * scale / 36f64.hypot(24.0);
        Self::centred(f, width, height)
    }

    /// Focal `f` px with the principal point at the centre of a `width` x `height`
    /// image, focal free to refine.
    pub(crate) fn centred(f: f64, width: u32, height: u32) -> Self {
        let (w, h) = (width as f64, height as f64);
        Self {
            refine_focal: true,
            ..Self::pinhole(f, f, w / 2.0, h / 2.0)
        }
    }

    /// Normalised (undistorted) image coordinates to pixels.
    pub fn to_pixel(&self, x: f64, y: f64) -> [f64; 2] {
        let (xd, yd) = self.distortion.distort(x, y);
        [self.fx * xd + self.cx, self.fy * yd + self.cy]
    }

    /// Pixels to normalised (undistorted) image coordinates.
    pub fn from_pixel(&self, px: [f64; 2]) -> (f64, f64) {
        self.distortion
            .undistort((px[0] - self.cx) / self.fx, (px[1] - self.cy) / self.fy)
    }

    pub fn scaled_focal(&self, s: f64) -> Self {
        Self {
            fx: self.fx * s,
            fy: self.fy * s,
            ..*self
        }
    }
}

/// The recorded frame (w, h px) that a `width` x `height` image was cut from, turned
/// to the image's orientation, and the image's px per frame px. The image is taken to
/// be a centred crop of the frame, scaled so that it spans the frame along one axis.
/// `None`, or a frame with a zero side, means the image is the frame.
pub(crate) fn frame_fit(width: u32, height: u32, frame: Option<(u32, u32)>) -> (f64, f64, f64) {
    let (w, h) = (width as f64, height as f64);
    let (mut fw, mut fh) = match frame {
        Some((a, b)) if a > 0 && b > 0 => (a as f64, b as f64),
        _ => (w, h),
    };
    if fw != fh && w != h && (fw > fh) != (w > h) {
        std::mem::swap(&mut fw, &mut fh);
    }
    (fw, fh, (w / fw).max(h / fh))
}

/// Camera orientation in degrees.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Orientation {
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl Orientation {
    pub fn new(yaw: f64, pitch: f64, roll: f64) -> Self {
        Self { yaw, pitch, roll }
    }

    /// Rotation taking camera-frame vectors to ENU (columns: right, down, forward).
    pub fn enu_from_cam(&self) -> Matrix3<f64> {
        let (y, p, r) = (
            self.yaw.to_radians(),
            self.pitch.to_radians(),
            self.roll.to_radians(),
        );
        let f = Vector3::new(y.sin() * p.cos(), y.cos() * p.cos(), p.sin());
        let r0 = Vector3::new(y.cos(), -y.sin(), 0.0);
        let u0 = r0.cross(&f);
        let right = r0 * r.cos() - u0 * r.sin();
        let up = u0 * r.cos() + r0 * r.sin();
        Matrix3::from_columns(&[right, -up, f])
    }

    /// Derivatives of [`Self::enu_from_cam`] with respect to yaw, pitch and roll (per radian).
    pub fn enu_from_cam_partials(&self) -> [Matrix3<f64>; 3] {
        let (y, p, r) = (
            self.yaw.to_radians(),
            self.pitch.to_radians(),
            self.roll.to_radians(),
        );
        let f = Vector3::new(y.sin() * p.cos(), y.cos() * p.cos(), p.sin());
        let r0 = Vector3::new(y.cos(), -y.sin(), 0.0);
        let u0 = r0.cross(&f);
        let columns = |dr0: Vector3<f64>, du0: Vector3<f64>, df: Vector3<f64>| {
            let right = dr0 * r.cos() - du0 * r.sin();
            let up = du0 * r.cos() + dr0 * r.sin();
            Matrix3::from_columns(&[right, -up, df])
        };
        // Yaw and pitch move r0 and f (and so u0 = r0 × f); roll turns right and up.
        let df_y = Vector3::new(y.cos() * p.cos(), -y.sin() * p.cos(), 0.0);
        let dr0_y = Vector3::new(-y.sin(), -y.cos(), 0.0);
        let df_p = Vector3::new(-y.sin() * p.sin(), -y.cos() * p.sin(), p.cos());
        let right_r = -r0 * r.sin() - u0 * r.cos();
        let up_r = -u0 * r.sin() + r0 * r.cos();
        [
            columns(dr0_y, dr0_y.cross(&f) + r0.cross(&df_y), df_y),
            columns(Vector3::zeros(), r0.cross(&df_p), df_p),
            Matrix3::from_columns(&[right_r, -up_r, Vector3::zeros()]),
        ]
    }

    /// Inverse of [`Self::enu_from_cam`].
    pub fn from_enu_from_cam(m: &Matrix3<f64>) -> Self {
        let right = m.column(0).into_owned();
        let f = m.column(2).into_owned();
        let yaw = f.x.atan2(f.y);
        let pitch = f.z.clamp(-1.0, 1.0).asin();
        let r0 = Vector3::new(yaw.cos(), -yaw.sin(), 0.0);
        let u0 = r0.cross(&f);
        let roll = (-right.dot(&u0)).atan2(right.dot(&r0));
        Self::new(
            yaw.to_degrees().rem_euclid(360.0),
            pitch.to_degrees(),
            roll.to_degrees(),
        )
    }
}

/// Serializable camera description (e.g. a sidecar JSON saved with the photo).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CameraParams {
    pub position: LonLatAlt,
    pub orientation: Orientation,
    pub intrinsics: Intrinsics,
    pub width: u32,
    pub height: u32,
    #[serde(default = "default_k")]
    pub refraction_k: f64,
}

fn default_k() -> f64 {
    DEFAULT_REFRACTION_K
}

impl From<&Camera> for CameraParams {
    fn from(c: &Camera) -> Self {
        Self {
            position: c.position,
            orientation: c.orientation,
            intrinsics: c.intrinsics,
            width: c.width,
            height: c.height,
            refraction_k: c.refraction_k,
        }
    }
}

impl From<CameraParams> for Camera {
    fn from(p: CameraParams) -> Self {
        Camera::with_refraction(
            p.position,
            p.orientation,
            p.intrinsics,
            p.width,
            p.height,
            p.refraction_k,
        )
    }
}

/// A fully posed camera. Heights are DEM (orthometric) heights.
#[derive(Debug, Clone)]
pub struct Camera {
    pub position: LonLatAlt,
    pub orientation: Orientation,
    pub intrinsics: Intrinsics,
    pub width: u32,
    pub height: u32,
    /// Refraction coefficient applied to terrain and projected points.
    pub refraction_k: f64,
    frame: EnuFrame,
    cam_from_enu: Matrix3<f64>,
}

impl Camera {
    pub fn new(
        position: LonLatAlt,
        orientation: Orientation,
        intrinsics: Intrinsics,
        width: u32,
        height: u32,
    ) -> Self {
        Self::with_refraction(
            position,
            orientation,
            intrinsics,
            width,
            height,
            DEFAULT_REFRACTION_K,
        )
    }

    pub fn with_refraction(
        position: LonLatAlt,
        orientation: Orientation,
        intrinsics: Intrinsics,
        width: u32,
        height: u32,
        refraction_k: f64,
    ) -> Self {
        Self {
            position,
            orientation,
            intrinsics,
            width,
            height,
            refraction_k,
            frame: EnuFrame::new(position),
            cam_from_enu: orientation.enu_from_cam().transpose(),
        }
    }

    pub fn frame(&self) -> &EnuFrame {
        &self.frame
    }

    pub fn sphere(&self) -> LocalSphere {
        LocalSphere::new(self.position, self.refraction_k)
    }

    /// Apparent ENU offset of a world point from the camera, including the
    /// refraction lift used by the terrain model.
    pub fn apparent_enu(&self, p: LonLatAlt) -> Vector3<f64> {
        let mut v = self.frame.geodetic_to_enu(p);
        let d = v.x.hypot(v.y);
        if d > 0.0 {
            let r = azimuth_radius(self.position.lat.to_radians(), v.x.atan2(v.y));
            v.z += refraction_lift(d, r, self.refraction_k);
        }
        v
    }

    /// The camera-frame vector and the pixel of world point `p`, as [`Self::project`].
    pub fn project_cam(&self, p: LonLatAlt) -> Option<(Vector3<f64>, [f64; 2])> {
        let c = self.enu_to_cam(&self.apparent_enu(p));
        Some((c, self.cam_to_pixel(&c)?))
    }

    pub fn enu_to_cam(&self, v: &Vector3<f64>) -> Vector3<f64> {
        self.cam_from_enu * v
    }

    pub fn cam_to_enu(&self, v: &Vector3<f64>) -> Vector3<f64> {
        self.cam_from_enu.transpose() * v
    }

    /// Projects a camera-frame vector; `None` if it is not in front of the camera.
    pub fn cam_to_pixel(&self, c: &Vector3<f64>) -> Option<[f64; 2]> {
        (c.z > 1e-9).then(|| self.intrinsics.to_pixel(c.x / c.z, c.y / c.z))
    }

    /// Pixel of a world point (ignoring occlusion), if it is in front of the camera.
    pub fn project(&self, p: LonLatAlt) -> Option<[f64; 2]> {
        self.cam_to_pixel(&self.enu_to_cam(&self.apparent_enu(p)))
    }

    /// Unit ENU direction of the ray through a pixel.
    pub fn pixel_to_enu_dir(&self, px: [f64; 2]) -> Vector3<f64> {
        let (x, y) = self.intrinsics.from_pixel(px);
        self.cam_to_enu(&Vector3::new(x, y, 1.0)).normalize()
    }

    /// Pixel of an ENU direction (any length).
    pub fn enu_dir_to_pixel(&self, v: &Vector3<f64>) -> Option<[f64; 2]> {
        self.cam_to_pixel(&self.enu_to_cam(v))
    }

    pub fn in_frame(&self, px: [f64; 2]) -> bool {
        px[0] >= 0.0 && px[1] >= 0.0 && px[0] <= self.width as f64 && px[1] <= self.height as f64
    }

    /// Copy with a new pose, keeping intrinsics and image size.
    pub fn with_pose(&self, position: LonLatAlt, orientation: Orientation) -> Self {
        Self::with_refraction(
            position,
            orientation,
            self.intrinsics,
            self.width,
            self.height,
            self.refraction_k,
        )
    }

    pub fn with_intrinsics(&self, intrinsics: Intrinsics) -> Self {
        Self {
            intrinsics,
            ..self.clone()
        }
    }
}

/// Azimuth (radians, clockwise from north) and elevation angle of an ENU vector.
pub fn az_el(v: &Vector3<f64>) -> (f64, f64) {
    (
        v.x.atan2(v.y).rem_euclid(std::f64::consts::TAU),
        v.z.atan2(geo_util::hypot(v.x, v.y)),
    )
}

/// Unit ENU vector for an azimuth and elevation angle (radians).
pub fn az_el_to_enu(az: f64, el: f64) -> Vector3<f64> {
    Vector3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin())
}
