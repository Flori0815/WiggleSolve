//! Double-precision 3D math: vectors and column-major 4×4 transforms.

use serde::{Deserialize, Serialize};

/// 3D vector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Vec3 { x, y, z }
    }
    pub fn from_array(a: [f64; 3]) -> Self {
        Vec3::new(a[0], a[1], a[2])
    }
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
    pub fn dot(self, v: Vec3) -> f64 {
        self.x * v.x + self.y * v.y + self.z * v.z
    }
    pub fn cross(self, v: Vec3) -> Vec3 {
        Vec3::new(self.y * v.z - self.z * v.y, self.z * v.x - self.x * v.z, self.x * v.y - self.y * v.x)
    }
    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }
    /// Unit vector; the zero vector stays zero.
    pub fn normalize(self) -> Vec3 {
        let l = self.length();
        if l == 0.0 {
            Vec3::ZERO
        } else {
            self.scale(1.0 / l)
        }
    }
    pub fn add(self, v: Vec3) -> Vec3 {
        Vec3::new(self.x + v.x, self.y + v.y, self.z + v.z)
    }
    pub fn sub(self, v: Vec3) -> Vec3 {
        Vec3::new(self.x - v.x, self.y - v.y, self.z - v.z)
    }
    pub fn scale(self, s: f64) -> Vec3 {
        Vec3::new(self.x * s, self.y * s, self.z * s)
    }
    pub fn distance(self, v: Vec3) -> f64 {
        self.sub(v).length()
    }
}

/// Principal axis of a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn vector(self) -> [f64; 3] {
        match self {
            Axis::X => [1.0, 0.0, 0.0],
            Axis::Y => [0.0, 1.0, 0.0],
            Axis::Z => [0.0, 0.0, 1.0],
        }
    }
    /// Principal axis closest to a vector (ties resolve x → y → z).
    pub fn nearest(v: [f64; 3]) -> Axis {
        let [x, y, z] = v.map(f64::abs);
        if x >= y && x >= z {
            Axis::X
        } else if y >= z {
            Axis::Y
        } else {
            Axis::Z
        }
    }
}

/// Column-major 4×4 matrix: translation at indices 12, 13, 14.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat4(pub [f64; 16]);

impl Default for Mat4 {
    fn default() -> Self {
        Mat4::IDENTITY
    }
}

impl Mat4 {
    pub const IDENTITY: Mat4 = Mat4([1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);

    /// From 16 column-major values; `None` if the slice has another length.
    pub fn from_slice(v: &[f64]) -> Option<Mat4> {
        <[f64; 16]>::try_from(v).ok().map(Mat4)
    }
    pub fn translation(x: f64, y: f64, z: f64) -> Mat4 {
        let mut m = Mat4::IDENTITY;
        m.0[12] = x;
        m.0[13] = y;
        m.0[14] = z;
        m
    }
    /// Rotation of `theta` about an arbitrary axis (Rodrigues); a zero axis falls back to +Z.
    pub fn rotation(axis: [f64; 3], theta: f64) -> Mat4 {
        let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        let [x, y, z] = if len < 1e-12 { [0.0, 0.0, 1.0] } else { axis.map(|a| a / len) };
        let (s, c) = theta.sin_cos();
        let t = 1.0 - c;
        Mat4([
            t * x * x + c,
            t * x * y + s * z,
            t * x * z - s * y,
            0.0,
            t * x * y - s * z,
            t * y * y + c,
            t * y * z + s * x,
            0.0,
            t * x * z + s * y,
            t * y * z - s * x,
            t * z * z + c,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
        ])
    }

    pub fn mul(&self, b: &Mat4) -> Mat4 {
        let a = &self.0;
        let b = &b.0;
        let mut out = [0.0; 16];
        for c in 0..4 {
            for r in 0..4 {
                out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
            }
        }
        Mat4(out)
    }
    /// `self · T(x, y, z)`.
    pub fn translate(&self, x: f64, y: f64, z: f64) -> Mat4 {
        self.mul(&Mat4::translation(x, y, z))
    }
    /// `self · R(axis, theta)`.
    pub fn rotate(&self, axis: [f64; 3], theta: f64) -> Mat4 {
        self.mul(&Mat4::rotation(axis, theta))
    }
    pub fn position(&self) -> Vec3 {
        Vec3::new(self.0[12], self.0[13], self.0[14])
    }
    pub fn with_position(mut self, p: Vec3) -> Mat4 {
        self.0[12] = p.x;
        self.0[13] = p.y;
        self.0[14] = p.z;
        self
    }
    pub fn transform_point(&self, v: Vec3) -> Vec3 {
        let m = &self.0;
        let w = m[3] * v.x + m[7] * v.y + m[11] * v.z + m[15];
        let inv_w = 1.0 / if w == 0.0 { 1.0 } else { w };
        Vec3::new(
            (m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12]) * inv_w,
            (m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13]) * inv_w,
            (m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14]) * inv_w,
        )
    }
    pub fn rotate_vector(&self, v: Vec3) -> Vec3 {
        let m = &self.0;
        Vec3::new(m[0] * v.x + m[4] * v.y + m[8] * v.z, m[1] * v.x + m[5] * v.y + m[9] * v.z, m[2] * v.x + m[6] * v.y + m[10] * v.z)
    }
    /// General inverse; `None` for a singular matrix.
    pub fn invert(&self) -> Option<Mat4> {
        let m = &self.0;
        let mut inv = [0.0; 16];
        inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11]
            - m[13] * m[7] * m[10];
        inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11]
            + m[12] * m[7] * m[10];
        inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11]
            - m[12] * m[7] * m[9];
        inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10]
            + m[12] * m[6] * m[9];
        inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11]
            + m[13] * m[3] * m[10];
        inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11]
            - m[12] * m[3] * m[10];
        inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11]
            + m[12] * m[3] * m[9];
        inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10]
            - m[12] * m[2] * m[9];
        inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7]
            - m[13] * m[3] * m[6];
        inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7]
            + m[12] * m[3] * m[6];
        inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7]
            - m[12] * m[3] * m[5];
        inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6]
            + m[12] * m[2] * m[5];
        inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7]
            + m[9] * m[3] * m[6];
        inv[7] =
            m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
        inv[11] =
            -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
        inv[15] =
            m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
        let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
        if det == 0.0 {
            return None;
        }
        Some(Mat4(inv.map(|v| v / det)))
    }
    /// Inverse of a rigid transform: `[Rᵀ, −Rᵀt]`.
    pub fn invert_rigid(&self) -> Mat4 {
        let m = &self.0;
        let (t0, t1, t2) = (m[12], m[13], m[14]);
        Mat4([
            m[0],
            m[4],
            m[8],
            0.0,
            m[1],
            m[5],
            m[9],
            0.0,
            m[2],
            m[6],
            m[10],
            0.0,
            -(m[0] * t0 + m[1] * t1 + m[2] * t2),
            -(m[4] * t0 + m[5] * t1 + m[6] * t2),
            -(m[8] * t0 + m[9] * t1 + m[10] * t2),
            1.0,
        ])
    }
}

/// Dense linear algebra for the solvers.
pub mod linalg {
    /// Solves `A x = b` by Gaussian elimination with partial pivoting; `None` if singular.
    pub fn solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
        let n = b.len();
        let mut m: Vec<Vec<f64>> = a.iter().zip(b).map(|(row, bi)| row.iter().copied().chain([*bi]).collect()).collect();
        for col in 0..n {
            let pivot = (col..n).max_by(|&i, &j| m[i][col].abs().total_cmp(&m[j][col].abs()))?;
            if m[pivot][col].abs() < 1e-14 {
                return None;
            }
            m.swap(col, pivot);
            for r in col + 1..n {
                let f = m[r][col] / m[col][col];
                for c in col..=n {
                    m[r][c] -= f * m[col][c];
                }
            }
        }
        let mut x = vec![0.0; n];
        for r in (0..n).rev() {
            let s: f64 = (r + 1..n).map(|c| m[r][c] * x[c]).sum();
            x[r] = (m[r][n] - s) / m[r][r];
        }
        Some(x)
    }

    /// Numerical rank (row reduction with partial pivoting, relative tolerance).
    pub fn rank(a: &[Vec<f64>], rel_tol: f64) -> usize {
        let mut m: Vec<Vec<f64>> = a.to_vec();
        let rows = m.len();
        let cols = m.first().map_or(0, Vec::len);
        let scale = m.iter().flatten().fold(1e-300f64, |s, v| s.max(v.abs()));
        let mut r = 0;
        for c in 0..cols {
            if r >= rows {
                break;
            }
            let pivot = (r..rows).max_by(|&i, &j| m[i][c].abs().total_cmp(&m[j][c].abs())).unwrap_or(r);
            if m[pivot][c].abs() <= rel_tol * scale {
                continue;
            }
            m.swap(r, pivot);
            for i in r + 1..rows {
                let f = m[i][c] / m[r][c];
                for k in c..cols {
                    m[i][k] -= f * m[r][k];
                }
            }
            r += 1;
        }
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &Mat4, b: &Mat4) -> bool {
        a.0.iter().zip(&b.0).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn rotation_and_inverse() {
        let m = Mat4::translation(1.0, 2.0, 3.0).rotate([1.0, 2.0, 3.0], 0.7);
        assert!(close(&m.mul(&m.invert().unwrap()), &Mat4::IDENTITY));
        assert!(close(&m.mul(&m.invert_rigid()), &Mat4::IDENTITY));
        let v = Mat4::rotation([0.0, 0.0, -1.0], std::f64::consts::FRAC_PI_2).rotate_vector(Vec3::new(1.0, 0.0, 0.0));
        assert!((v.y + 1.0).abs() < 1e-12);
        assert!(Mat4([0.0; 16]).invert().is_none());
        assert_eq!(Axis::nearest([0.1, -0.9, 0.2]), Axis::Y);
    }

    #[test]
    fn linear_algebra() {
        assert_eq!(linalg::solve(&[vec![0.0, 1.0], vec![2.0, 0.0]], &[3.0, 4.0]), Some(vec![2.0, 3.0]));
        assert_eq!(linalg::solve(&[vec![1.0, 2.0], vec![2.0, 4.0]], &[1.0, 2.0]), None);
        assert_eq!(linalg::rank(&[vec![1.0, 2.0], vec![2.0, 4.0]], 1e-8), 1);
    }
}
