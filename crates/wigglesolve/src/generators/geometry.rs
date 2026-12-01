//! Geometry shared by the high-lift and control-surface generators.

use crate::format::round_to;
use crate::visual::{Point2, Point3};

/// Frame of a swept hinge line: x' normal to the hinge line (aft), y up, z'
/// along the hinge line (outboard), obtained by rotating the world frame about
/// y by `sweep`.
#[derive(Clone, Copy, Debug)]
pub struct SweptFrame {
    c: f64,
    s: f64,
    origin: Point3,
}

impl SweptFrame {
    pub fn new(sweep: f64, origin: Point3) -> SweptFrame {
        SweptFrame { c: sweep.cos(), s: sweep.sin(), origin }
    }

    pub fn rotate(&self, [x, y, z]: Point3) -> Point3 {
        [self.c * x + self.s * z, y, -self.s * x + self.c * z]
    }

    pub fn to_world(&self, q: Point3) -> Point3 {
        let [x, y, z] = self.rotate(q);
        [x + self.origin[0], y + self.origin[1], z + self.origin[2]]
    }

    /// Column-major frame at world point `at`; its x axis is rotated by `angle`
    /// about the hinge axis; `flip` reverses the hinge axis (z).
    #[rustfmt::skip]
    pub fn matrix(&self, at: Point3, angle: f64, flip: bool) -> Vec<f64> {
        let (ca, sa) = (angle.cos(), angle.sin());
        let f = if flip { -1.0 } else { 1.0 };
        let (c, s) = (self.c, self.s);
        [
            c * ca, sa, -s * ca, 0.0,
            -c * sa * f, ca * f, s * sa * f, 0.0,
            s * f, 0.0, c * f, 0.0,
            at[0], at[1], at[2], 1.0,
        ]
        .iter()
        .map(|v| round_to(*v, 1e12))
        .collect()
    }
}

/// Sweep angle (about y) and length in the xz plane of the line a → b.
pub fn line_sweep(a: Point3, b: Point3) -> (f64, f64) {
    let dx = b[0] - a[0];
    let dz = b[2] - a[2];
    (dx.atan2(dz), dx.hypot(dz))
}

/// Rotates a 2D point counter-clockwise by `angle`.
pub fn rotate2(p: Point2, angle: f64) -> Point2 {
    let (c, s) = (angle.cos(), angle.sin());
    [c * p[0] - s * p[1], s * p[0] + c * p[1]]
}

pub const DEG: f64 = std::f64::consts::PI / 180.0;

pub fn identity16() -> Vec<f64> {
    crate::math::Mat4::IDENTITY.0.to_vec()
}
