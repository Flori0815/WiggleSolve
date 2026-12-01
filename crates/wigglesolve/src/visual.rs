//! Mesh builders for body visuals (representation only; never read by the solver).

use crate::definition::{MeshKind, MeshVisual};
use crate::format::round_to;
use crate::math::{Mat4, Vec3};

pub type Point2 = [f64; 2];
pub type Point3 = [f64; 3];

/// Colour and opacity of a mesh.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Style {
    pub color: Option<String>,
    pub opacity: Option<f64>,
}

impl Style {
    pub fn color(color: &str) -> Style {
        Style { color: Some(color.into()), opacity: None }
    }
    pub fn with_opacity(mut self, opacity: f64) -> Style {
        self.opacity = Some(opacity);
        self
    }
}

fn r6(v: f64) -> f64 {
    round_to(v, 1e6)
}

fn mesh(vertices: Vec<f64>, indices: Vec<u32>, style: Style) -> MeshVisual {
    MeshVisual { kind: MeshKind::Mesh, vertices, indices, color: style.color, opacity: style.opacity }
}

/// Axis-aligned box from `min` to `max`.
pub fn box_mesh(min: Point3, max: Point3, style: Style) -> MeshVisual {
    let [x0, y0, z0] = min;
    let [x1, y1, z1] = max;
    prism_mesh(&[[x0, y0], [x1, y0], [x1, y1], [x0, y1]], z0, z1, style)
}

// Corner order: 0-3 at the start (ring), 4-7 at the end (same ring).
const BOX_INDICES: [u32; 36] = [
    0, 2, 1, 0, 3, 2, // start cap
    4, 5, 6, 4, 6, 7, // end cap
    0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7,
];

/// Box of `width` × `height` cross-section from `a` to `b`.
pub fn beam_mesh(a: Point3, b: Point3, width: f64, height: f64, style: Style) -> MeshVisual {
    let start = Vec3::from_array(a);
    let axis = Vec3::from_array(b).sub(start);
    let u = axis.normalize();
    let helper = if u.z.abs() < 0.9 { Vec3::new(0.0, 0.0, 1.0) } else { Vec3::new(1.0, 0.0, 0.0) };
    let v = u.cross(helper).normalize().scale(width / 2.0);
    let w = u.cross(v).normalize().scale(height / 2.0);
    let mut vertices = Vec::with_capacity(24);
    for end in [start, start.add(axis)] {
        for p in [end.sub(v).sub(w), end.add(v).sub(w), end.add(v).add(w), end.sub(v).add(w)] {
            vertices.extend([r6(p.x), r6(p.y), r6(p.z)]);
        }
    }
    mesh(vertices, BOX_INDICES.to_vec(), style)
}

/// Skins two sections with the same number (≥ 3) of points; caps are fan-triangulated.
pub fn loft_mesh(a: &[Point3], b: &[Point3], style: Style) -> MeshVisual {
    assert!(a.len() == b.len() && a.len() >= 3, "loft_mesh needs two sections with the same number (≥ 3) of points");
    let n = a.len() as u32;
    let vertices = a.iter().chain(b).flat_map(|p| p.map(r6)).collect();
    let mut indices = Vec::new();
    for i in 1..n - 1 {
        indices.extend([0, i + 1, i]);
        indices.extend([n, n + i, n + i + 1]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        indices.extend([i, j, n + j, i, n + j, n + i]);
    }
    mesh(vertices, indices, style)
}

/// Extrudes a convex polygon in the xy plane from `z0` to `z1`.
pub fn prism_mesh(profile: &[Point2], z0: f64, z1: f64, style: Style) -> MeshVisual {
    let a: Vec<Point3> = profile.iter().map(|&[x, y]| [x, y, z0]).collect();
    let b: Vec<Point3> = profile.iter().map(|&[x, y]| [x, y, z1]).collect();
    loft_mesh(&a, &b, style)
}

/// Visual from world-space triangle soup (e.g. an STL of the reference pose), in
/// the frame of a body at `body_transform`; `scale` converts file units.
pub fn mesh_from_world_triangles(body_transform: &Mat4, positions: &[f64], scale: f64, style: Style) -> MeshVisual {
    let to_local = body_transform.invert().unwrap_or(Mat4::IDENTITY);
    let vertices: Vec<f64> = positions
        .chunks_exact(3)
        .flat_map(|p| to_local.transform_point(Vec3::new(p[0] * scale, p[1] * scale, p[2] * scale)).to_array().map(r6))
        .collect();
    let triangles = (vertices.len() / 9) as u32;
    mesh(vertices, (0..triangles * 3).collect(), style)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_has_eight_corners_and_twelve_triangles() {
        let m = box_mesh([0.0; 3], [1.0, 2.0, 3.0], Style::color("#fff"));
        assert_eq!(m.vertices.len(), 24);
        assert_eq!(m.indices.len(), 36);
        assert_eq!(m.color.as_deref(), Some("#fff"));
    }

    #[test]
    fn beam_spans_its_end_points() {
        let m = beam_mesh([0.0; 3], [2.0, 0.0, 0.0], 0.2, 0.4, Style::default());
        let xs: Vec<f64> = m.vertices.chunks(3).map(|p| p[0]).collect();
        assert_eq!(xs, vec![0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 2.0]);
        let ys: Vec<f64> = m.vertices.chunks(3).map(|p| p[1].abs()).collect();
        assert!(ys.iter().all(|y| (y - 0.1).abs() < 1e-12));
    }

    #[test]
    fn world_triangles_are_converted_to_the_body_frame() {
        let t = Mat4::translation(1.0, 0.0, 0.0);
        let m = mesh_from_world_triangles(&t, &[1.0, 0.0, 0.0, 2.0, 0.0, 0.0, 1.0, 1.0, 0.0, 9.0], 1.0, Style::default());
        assert_eq!(m.vertices, vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        assert_eq!(m.indices, vec![0, 1, 2]);
    }
}
