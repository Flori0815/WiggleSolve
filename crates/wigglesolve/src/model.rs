//! Runtime model: rigid bodies carrying node frames, joints, and the system that holds them.

use indexmap::IndexMap;

use crate::definition::{LookAt, MeshVisual};
use crate::math::{Mat4, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum JointType {
    Revolute,
    Prismatic,
}

/// One degree of freedom with limits; its axis is expressed in the frame of the pivot it acts about.
#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub id: String,
    pub kind: JointType,
    pub axis: [f64; 3],
    pub value: f64,
    pub limits: [f64; 2],
}

impl Joint {
    pub fn new(id: &str, kind: JointType, axis: [f64; 3], limits: [f64; 2]) -> Self {
        Joint { id: id.to_string(), kind, axis, value: 0.0, limits }
    }
    pub fn clamp(&self, v: f64) -> f64 {
        v.max(self.limits[0]).min(self.limits[1])
    }
    /// Local transform for moving this joint by `amount`.
    pub fn transform(&self, amount: f64) -> Mat4 {
        match self.kind {
            JointType::Revolute => Mat4::rotation(self.axis, amount),
            JointType::Prismatic => Mat4::translation(self.axis[0] * amount, self.axis[1] * amount, self.axis[2] * amount),
        }
    }
}

/// A coordinate frame, on a body (`local` relative to it) or global (`absolute` fixed).
#[derive(Clone, Debug, PartialEq)]
pub struct Node {
    pub id: String,
    pub body: Option<String>,
    pub local: Mat4,
    pub absolute: Mat4,
    pub anchor: bool,
    pub look_at: Option<LookAt>,
}

/// A group of nodes that moves as one rigid part.
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub id: String,
    pub transform: Mat4,
    /// Node ids in definition order.
    pub nodes: Vec<String>,
    pub visuals: Vec<MeshVisual>,
}

/// Bodies, nodes and joints in definition order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct System {
    pub bodies: IndexMap<String, Body>,
    pub nodes: IndexMap<String, Node>,
    pub joints: IndexMap<String, Joint>,
}

impl System {
    pub fn body_of(&self, node: &str) -> Option<&str> {
        self.nodes.get(node).and_then(|n| n.body.as_deref())
    }

    pub fn position(&self, node: &str) -> Option<Vec3> {
        self.nodes.get(node).map(|n| n.absolute.position())
    }

    /// Recomputes `absolute = body.transform · local` for one body's nodes.
    pub fn update_body(&mut self, body: &str) {
        let Some(b) = self.bodies.get(body) else { return };
        let t = b.transform;
        for id in &b.nodes {
            if let Some(n) = self.nodes.get_mut(id) {
                n.absolute = t.mul(&n.local);
            }
        }
    }

    pub fn update_all(&mut self) {
        let ids: Vec<String> = self.bodies.keys().cloned().collect();
        for id in ids {
            self.update_body(&id);
        }
    }

    /// Moves bodies by a joint increment in the pivot frame: `T ← P · J(δ) · P⁻¹ · T`.
    pub fn apply_joint_delta(&mut self, joint: &Joint, pivot: &str, bodies: &[String], delta: f64) {
        if delta.abs() < 1e-8 {
            return;
        }
        let Some(p) = self.nodes.get(pivot).map(|n| n.absolute) else { return };
        let Some(p_inv) = p.invert() else { return };
        let step = p.mul(&joint.transform(delta)).mul(&p_inv);
        for id in bodies {
            if let Some(b) = self.bodies.get_mut(id) {
                b.transform = step.mul(&b.transform);
            } else {
                continue;
            }
            self.update_body(id);
        }
    }

    /// Re-aims a node's local frame by its look-at alignment (definition phase).
    pub fn apply_look_at(&mut self, node_id: &str) {
        let Some(node) = self.nodes.get(node_id) else { return };
        let Some(look) = node.look_at.clone() else { return };
        let Some(target) = self.position(&look.target) else { return };
        let parent = node.body.as_ref().and_then(|b| self.bodies.get(b)).map_or(Mat4::IDENTITY, |b| b.transform);
        let my_pos = node.absolute.position();
        let world_dir = target.sub(my_pos).normalize();
        if world_dir.length() < 1e-6 {
            return;
        }
        let Some(parent_inv) = parent.invert() else { return };
        let z = parent_inv.rotate_vector(world_dir).normalize();
        let mut x = Vec3::new(1.0, 0.0, 0.0);
        if z.dot(x).abs() > 0.99 {
            x = Vec3::new(0.0, 1.0, 0.0);
        }
        let y = z.cross(x).normalize();
        let x = y.cross(z).normalize();
        let cols = match look.axis {
            crate::math::Axis::Z => [x, y, z],
            crate::math::Axis::X => [z, x, y],
            crate::math::Axis::Y => [y, z, x],
        };
        let mut m = Mat4::IDENTITY;
        for (c, v) in cols.iter().enumerate() {
            m.0[c * 4] = v.x;
            m.0[c * 4 + 1] = v.y;
            m.0[c * 4 + 2] = v.z;
        }
        if let (Some(roll_axis), Some(roll_target)) = (look.roll_axis, look.roll_target.as_deref()) {
            if roll_axis != look.axis {
                if let Some(sec_pos) = self.position(roll_target) {
                    let sec_dir = sec_pos.sub(my_pos);
                    if sec_dir.length() > 1e-6 {
                        let sec_local = parent_inv.rotate_vector(sec_dir.normalize()).normalize();
                        let sec_proj = sec_local.sub(z.scale(sec_local.dot(z)));
                        let cur = m.rotate_vector(Vec3::from_array(roll_axis.vector()));
                        let cur_proj = cur.sub(z.scale(cur.dot(z)));
                        if sec_proj.length() > 1e-6 && cur_proj.length() > 1e-6 {
                            let (a, b) = (cur_proj.normalize(), sec_proj.normalize());
                            let theta = a.cross(b).dot(z).atan2(a.dot(b).clamp(-1.0, 1.0));
                            m = Mat4::rotation(z.to_array(), theta).mul(&m);
                        }
                    }
                }
            }
        }
        let p = self.nodes[node_id].local.position();
        if let Some(n) = self.nodes.get_mut(node_id) {
            n.local = m.with_position(p);
        }
        if let Some(b) = self.nodes[node_id].body.clone() {
            self.update_body(&b);
        }
    }
}

/// Joint values, body placements and node frames, to return to later.
#[derive(Clone, Debug, PartialEq)]
pub struct Snapshot {
    joints: IndexMap<String, f64>,
    bodies: IndexMap<String, Mat4>,
    nodes: IndexMap<String, (Mat4, Mat4)>,
}

impl Snapshot {
    pub fn capture(s: &System) -> Snapshot {
        Snapshot {
            joints: s.joints.iter().map(|(k, j)| (k.clone(), j.value)).collect(),
            bodies: s.bodies.iter().map(|(k, b)| (k.clone(), b.transform)).collect(),
            nodes: s.nodes.iter().map(|(k, n)| (k.clone(), (n.local, n.absolute))).collect(),
        }
    }
    pub fn restore(&self, s: &mut System) {
        for (k, j) in s.joints.iter_mut() {
            if let Some(v) = self.joints.get(k) {
                j.value = *v;
            }
        }
        for (k, b) in s.bodies.iter_mut() {
            if let Some(t) = self.bodies.get(k) {
                b.transform = *t;
            }
        }
        for (k, n) in s.nodes.iter_mut() {
            if let Some((l, a)) = self.nodes.get(k) {
                n.local = *l;
                if n.body.is_none() {
                    n.absolute = *a;
                }
            }
        }
        s.update_all();
    }
}
