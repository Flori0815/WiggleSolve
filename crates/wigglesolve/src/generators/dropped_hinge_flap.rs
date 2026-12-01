//! Dropped-hinge trailing-edge flap with two supports on a swept wing.
//!
//! World: x = aft, y = up, z = outboard. The hinge line is swept by
//! `hinge_sweep`; sections are defined in the plane normal to it (x' aft, y up)
//! and scaled about the hinge point by the local taper factor, so the trailing
//! edge has its own (smaller) sweep.
//!
//! Topology (only what the kinematics needs; everything else is a mesh):
//! - The flap is split at `split_station` into two panels joined by a revolute
//!   joint parallel to the hinge line, inside the flap section at
//!   `split_chord_fraction` of the chord — the only relative freedom between them.
//! - Spanwise-fixed support: the hinge lever is part of its panel and meets the
//!   wing in a spherical joint.
//! - Spanwise-free support: a separate lever swivels on a flap-fixed axis
//!   (normal to the hinge line) and meets the wing in a spherical joint.
//! - Each support: rotary actuator → crank → drive strut (rod ends) → lug.
//!   Both rotary actuators are driven independently (`gra_1`, `gra_2`); any
//!   difference between them is taken by the split joint.
//!
//! Mobility: 2 panels + 1 lever (18) − split revolute (5) − fixed spherical (3)
//! − swivel revolute (5) − free spherical (3) − 2 struts (2) = 0. Because the
//! split axis is offset from the hinge line, the closures are strongly coupled
//! and are solved simultaneously (`close_loops`).

use super::geometry::{SweptFrame, DEG};
use super::{body, pair, revolute, single_loop};
use crate::definition::{
    ActuatorDef, BodyDef, Condition, JointDef, LoopJoint, MechanismDefinition, MeshVisual, NodeDef, Operation, SystemDef,
};
use crate::math::Axis;
use crate::model::JointType;
use crate::visual::{beam_mesh, loft_mesh, Point2, Point3, Style};
use crate::Error;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spanwise {
    Fixed,
    Free,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportSpec {
    /// Station along the hinge line.
    pub station: f64,
    pub spanwise: Spanwise,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DroppedHingeFlapParams {
    pub name: String,
    pub description: String,
    /// Extent of the flap along the hinge line [root, tip].
    pub span: [f64; 2],
    /// Station of the split between the two panels (along the hinge line).
    pub split_station: f64,
    /// Split axis inside the flap section, as fraction of the local chord from the leading edge.
    pub split_chord_fraction: f64,
    /// One support per panel; exactly one spanwise fixed.
    pub supports: [SupportSpec; 2],
    /// Sweep of the hinge line (rad, positive = tip aft).
    pub hinge_sweep: f64,
    /// Tip-to-root chord ratio; the section scales linearly about the hinge point.
    pub taper: f64,
    /// Section geometry at the root, in the plane normal to the hinge line (x aft, y up).
    pub hinge: Point2,
    /// Drive-strut attachment lug on the flap.
    pub lug: Point2,
    /// Swivel point of the free-support lever on the flap.
    pub lever_pivot: Point2,
    /// Flap section (convex polygon, counter-clockwise); index 0 is the leading edge.
    pub profile: Vec<Point2>,
    /// Rotary actuator output axis.
    pub actuator_axis: Point2,
    /// Crank length and reference direction (rad, 0 = pointing down).
    pub crank_length: f64,
    pub crank_angle: f64,
    /// Travel of each rotary actuator [min, max] in rad.
    pub drive_range: [f64; 2],
    /// Flap rotation about the hinge axis [min, max] in rad (negative = trailing edge down).
    pub flap_range: [f64; 2],
    /// Relative rotation of the panels at the split.
    pub split_range: [f64; 2],
    /// Swivel of the free-support lever.
    pub swivel_range: [f64; 2],
    /// Rotation of the fixed spherical hinge about the two axes normal to the hinge line.
    pub spherical_range: [f64; 2],
    /// Out-of-plane tilt of the drive struts on their rod ends.
    pub strut_tilt: [f64; 2],
    /// Scales the whole section geometry about the hinge point.
    pub chord_scale: f64,
    /// World position of the root hinge point; `None` = section coordinates are world coordinates.
    pub origin: Option<Point3>,
    /// Draw the wing spar (off when the flap is part of a larger wing model).
    pub wing_structure: bool,
    /// Drive group of the two rotary actuators.
    pub actuator_group: Option<String>,
    /// Loop convergence tolerance (length units).
    pub tolerance: f64,
    /// Levenberg–Marquardt damping λ of the simultaneous loop closure.
    pub damping: f64,
}

impl Default for DroppedHingeFlapParams {
    fn default() -> Self {
        DroppedHingeFlapParams {
            name: "Dropped-Hinge Flap (swept, tapered)".into(),
            description: "Two-panel tapered trailing-edge flap on the swept dropped hinge line of a swept wing. The panels are joined \
                by a single revolute joint whose axis lies inside the flap section at one third of the chord. Inboard \
                support: hinge lever fixed to the flap, spherical joint to the wing (spanwise fixed). Outboard support: \
                lever swivelling on a flap-fixed axis, spherical joint to the wing (spanwise free). Each support has its \
                own driven rotary actuator with crank and drive strut; differences between them are taken by the split."
                .into(),
            span: [0.0, 3.0],
            split_station: 1.5,
            split_chord_fraction: 1.0 / 3.0,
            supports: [SupportSpec { station: 0.75, spanwise: Spanwise::Fixed }, SupportSpec { station: 2.25, spanwise: Spanwise::Free }],
            hinge_sweep: 25.0 * DEG,
            taper: 0.6,
            hinge: [0.6, -0.3],
            lug: [0.55, -0.15],
            lever_pivot: [0.6, -0.09],
            profile: vec![[0.45, -0.06], [0.52, -0.1], [0.75, -0.08], [1.45, -0.11], [0.75, 0.0], [0.52, -0.01]],
            actuator_axis: [0.15, -0.05],
            crank_length: 0.15,
            crank_angle: 0.0,
            drive_range: [0.0, 60.0 * DEG],
            flap_range: [-70.0 * DEG, 10.0 * DEG],
            split_range: [-60.0 * DEG, 60.0 * DEG],
            swivel_range: [-15.0 * DEG, 15.0 * DEG],
            spherical_range: [-45.0 * DEG, 45.0 * DEG],
            strut_tilt: [-10.0 * DEG, 10.0 * DEG],
            chord_scale: 1.0,
            origin: None,
            wing_structure: true,
            actuator_group: None,
            tolerance: 1e-5,
            damping: 1e-3,
        }
    }
}

/// Ids of the elements generated for support / panel `i` (1-based).
#[derive(Clone, Debug)]
pub struct FlapIds {
    pub hinge: String,
    pub actuator: String,
    pub actuator_axis: String,
    pub crank: String,
    pub crank_tip: String,
    pub strut: String,
    pub strut_top: String,
    pub strut_end: String,
    pub strut_joint: String,
    pub strut_tilt_joint: String,
    pub panel: String,
    pub lug: String,
    pub lever: String,
    pub lever_pivot: String,
    pub lever_end: String,
    pub swivel_joint: String,
    pub spherical_joints: [String; 3],
}

pub fn flap_ids(i: usize) -> FlapIds {
    FlapIds {
        hinge: format!("hinge_{i}"),
        actuator: format!("gra_{i}"),
        actuator_axis: format!("gra_{i}_axis"),
        crank: format!("crank_{i}"),
        crank_tip: format!("crank_{i}_tip"),
        strut: format!("strut_{i}"),
        strut_top: format!("strut_{i}_top"),
        strut_end: format!("strut_{i}_end"),
        strut_joint: format!("strut_{i}_rot"),
        strut_tilt_joint: format!("strut_{i}_tilt"),
        panel: format!("flap_{i}"),
        lug: format!("flap_{i}_lug"),
        lever: format!("lever_{i}"),
        lever_pivot: format!("lever_{i}_pivot"),
        lever_end: format!("lever_{i}_end"),
        swivel_joint: format!("lever_{i}_swivel"),
        spherical_joints: [format!("hinge_{i}_x"), format!("hinge_{i}_y"), format!("hinge_{i}_z")],
    }
}

pub const FLAP_SPLIT_NODE: &str = "flap_split";
pub const FLAP_SPLIT_JOINT: &str = "flap_split_rot";

const WING: &str = "#64748b";
const FLAP: &str = "#94a3b8";
const DRIVE: &str = "#f59e0b";
const LEVER: &str = "#38bdf8";

/// Sections live in the plane normal to the hinge line (x aft, y up) at a
/// station `z` along it; a section point is scaled about the hinge point by the
/// local taper factor, then the hinge frame is swept about the world y axis.
struct HingeFrame<'a> {
    p: &'a DroppedHingeFlapParams,
    frame: SweptFrame,
    offset: Point3,
}

impl HingeFrame<'_> {
    fn new(p: &DroppedHingeFlapParams) -> HingeFrame<'_> {
        let frame = SweptFrame::new(p.hinge_sweep, [0.0; 3]);
        let hinge_root = frame.rotate([p.hinge[0], p.hinge[1], p.span[0]]);
        let offset = p.origin.map_or([0.0; 3], |o| [o[0] - hinge_root[0], o[1] - hinge_root[1], o[2] - hinge_root[2]]);
        HingeFrame { p, frame, offset }
    }
    fn scale(&self, z: f64) -> f64 {
        let [root, tip] = self.p.span;
        self.p.chord_scale * (1.0 + (self.p.taper - 1.0) * (z - root) / (tip - root))
    }
    fn point(&self, [x, y]: Point2, z: f64) -> Point3 {
        let k = self.scale(z);
        let h = self.p.hinge;
        let [wx, wy, wz] = self.frame.rotate([h[0] + k * (x - h[0]), h[1] + k * (y - h[1]), z]);
        [wx + self.offset[0], wy + self.offset[1], wz + self.offset[2]]
    }
    fn matrix(&self, q: Point2, z: f64, angle: f64) -> Vec<f64> {
        self.frame.matrix(self.point(q, z), angle, false)
    }
    fn section(&self, pts: &[Point2], z: f64) -> Vec<Point3> {
        pts.iter().map(|q| self.point(*q, z)).collect()
    }
    fn node(&self, id: &str, q: Point2, z: f64, angle: f64) -> NodeDef {
        NodeDef { id: id.into(), local_transform: self.matrix(q, z, angle), look_at: None, anchor: false }
    }
}

fn validate(p: &DroppedHingeFlapParams) -> Result<(), Error> {
    let [root, tip] = p.span;
    let mut errors = Vec::new();
    if !(root < p.split_station && p.split_station < tip) {
        errors.push("splitStation must lie inside span");
    }
    if !(p.supports[0].station > root && p.supports[0].station < p.split_station) {
        errors.push("support 1 must lie on the inboard panel");
    }
    if !(p.supports[1].station > p.split_station && p.supports[1].station < tip) {
        errors.push("support 2 must lie on the outboard panel");
    }
    if p.supports.iter().filter(|s| s.spanwise == Spanwise::Fixed).count() != 1 {
        errors.push("exactly one support must be spanwise fixed");
    }
    if p.crank_length <= 0.0 {
        errors.push("crankLength must be positive");
    }
    if !(p.taper > 0.0) {
        errors.push("taper must be positive");
    }
    if !(p.split_chord_fraction > 0.0 && p.split_chord_fraction < 1.0) {
        errors.push("splitChordFraction must lie between 0 and 1");
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(Error::Parameters(vec![format!("Invalid dropped-hinge flap parameters: {}", errors.join("; "))]))
    }
}

/// Trailing edge of a profile: the point furthest aft (first one on ties).
pub(crate) fn trailing_edge(profile: &[Point2]) -> Point2 {
    profile.iter().skip(1).fold(profile[0], |a, b| if b[0] > a[0] { *b } else { a })
}

/// Split axis point: at `split_chord_fraction` of the chord, midway between upper and lower surface.
fn split_point(p: &DroppedHingeFlapParams) -> Point2 {
    let le = p.profile[0];
    let te = trailing_edge(&p.profile);
    let x = le[0] + p.split_chord_fraction * (te[0] - le[0]);
    let n = p.profile.len();
    let ys: Vec<f64> = (0..n)
        .filter_map(|i| {
            let (a, b) = (p.profile[i], p.profile[(i + 1) % n]);
            ((a[0] - x) * (b[0] - x) <= 0.0 && a[0] != b[0]).then(|| a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]))
        })
        .collect();
    let lo = ys.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    [x, (lo + hi) / 2.0]
}

/// Generates a complete mechanism definition for a dropped-hinge flap.
pub fn dropped_hinge_flap(p: &DroppedHingeFlapParams) -> Result<MechanismDefinition, Error> {
    validate(p)?;
    let [root, tip] = p.span;
    let g = HingeFrame::new(p);
    let gap = 0.005 * p.chord_scale;
    let panel_spans = [[root, p.split_station - gap], [p.split_station + gap, tip]];
    let fixed = p.supports.iter().position(|s| s.spanwise == Spanwise::Fixed).unwrap() + 1;
    let free = 3 - fixed;
    let f_ids = flap_ids(fixed);
    let g_ids = flap_ids(free);
    let crank_tip = [p.actuator_axis[0] + p.crank_length * p.crank_angle.sin(), p.actuator_axis[1] - p.crank_length * p.crank_angle.cos()];
    let strut_angle = (p.lug[1] - crank_tip[1]).atan2(p.lug[0] - crank_tip[0]);
    let station = |i: usize| p.supports[i - 1].station;
    let beam = |a: Point2, b: Point2, z: f64, w: f64, color: &str| {
        beam_mesh(g.point(a, z), g.point(b, z), w * g.scale(z), w * g.scale(z), Style::color(color))
    };

    // ── Bodies ────────────────────────────────────────────────────────────────
    let rib_profile = [[0.0, -0.06], [p.hinge[0] + 0.04, p.hinge[1] - 0.02], [p.hinge[0] + 0.04, p.hinge[1] + 0.04], [0.0, 0.06]];
    let spar = [[-0.03, -0.06], [0.03, -0.06], [0.03, 0.06], [-0.03, 0.06]];
    let mut wing_visuals: Vec<MeshVisual> =
        if p.wing_structure { vec![loft_mesh(&g.section(&spar, root), &g.section(&spar, tip), Style::color(WING))] } else { vec![] };
    let t = 0.02 * p.chord_scale;
    let mut wing_nodes = Vec::new();
    for i in [1, 2] {
        let id = flap_ids(i);
        let z = station(i);
        wing_nodes.push(g.node(&id.hinge, p.hinge, z, 0.0));
        wing_nodes.push(g.node(&id.actuator_axis, p.actuator_axis, z, 0.0));
        wing_visuals.push(loft_mesh(&g.section(&rib_profile, z - 3.0 * t), &g.section(&rib_profile, z - 2.0 * t), Style::color(WING)));
    }
    let mut bodies: Vec<BodyDef> = vec![body("wing", wing_nodes, wing_visuals)];

    for i in [1, 2] {
        let id = flap_ids(i);
        let z = station(i);
        let [z_in, z_out] = panel_spans[i - 1];
        let bottom = if i == fixed { p.hinge } else { p.lever_pivot };
        let bracket = [
            [p.lug[0] - 0.03, p.lug[1] - 0.02],
            [bottom[0], bottom[1] - 0.02],
            [bottom[0] + 0.03, bottom[1]],
            p.profile[2],
            [p.lug[0] - 0.03, p.profile[1][1]],
        ];
        let mut flap_nodes = vec![g.node(&id.lug, p.lug, z, 0.0)];
        if i == fixed {
            flap_nodes.push(g.node(FLAP_SPLIT_NODE, split_point(p), p.split_station, 0.0));
        }
        if i == free {
            flap_nodes.push(g.node(&id.lever_pivot, p.lever_pivot, z, 0.0));
        }
        bodies.push(body(
            &id.crank,
            vec![g.node(&id.crank_tip, crank_tip, z, 0.0)],
            vec![beam(p.actuator_axis, crank_tip, z, 0.03, DRIVE)],
        ));
        bodies.push(body(
            &id.strut,
            vec![g.node(&id.strut_top, crank_tip, z, strut_angle), g.node(&id.strut_end, p.lug, z, 0.0)],
            vec![beam(crank_tip, p.lug, z, 0.02, DRIVE)],
        ));
        bodies.push(body(
            &id.panel,
            flap_nodes,
            vec![
                loft_mesh(&g.section(&p.profile, z_in), &g.section(&p.profile, z_out), Style::color(FLAP).with_opacity(0.6)),
                loft_mesh(&g.section(&bracket, z - t / 2.0), &g.section(&bracket, z + t / 2.0), Style::color(FLAP)),
            ],
        ));
        if i == free {
            bodies.push(body(&id.lever, vec![g.node(&id.lever_end, p.hinge, z, 0.0)], vec![beam(p.lever_pivot, p.hinge, z, 0.03, LEVER)]));
        }
    }

    // ── Joints and actuators ─────────────────────────────────────────────────
    let mut joints: Vec<JointDef> = Vec::new();
    for i in [1, 2] {
        let id = flap_ids(i);
        joints.push(revolute(&id.strut_joint, [0.0, 0.0, 1.0], [-std::f64::consts::PI, std::f64::consts::PI]));
        joints.push(revolute(&id.strut_tilt_joint, [0.0, 1.0, 0.0], p.strut_tilt));
    }
    // Each support has its own driven rotary actuator; the split joint keeps the
    // system statically determinate.
    let actuators: Vec<ActuatorDef> = [1, 2]
        .iter()
        .map(|&i| {
            let id = flap_ids(i);
            joints.push(revolute(&id.actuator, [0.0, 0.0, 1.0], p.drive_range));
            ActuatorDef {
                id: id.actuator,
                kind: JointType::Revolute,
                axis: Axis::Z,
                pivot_node: id.actuator_axis,
                moving_bodies: vec![id.crank, id.strut],
                group: p.actuator_group.clone(),
                outputs: vec![],
            }
        })
        .collect();
    let [sph_x, sph_y, sph_z] = &f_ids.spherical_joints;
    joints.push(revolute(sph_x, [1.0, 0.0, 0.0], p.spherical_range));
    joints.push(revolute(sph_y, [0.0, 1.0, 0.0], p.spherical_range));
    joints.push(revolute(sph_z, [0.0, 0.0, 1.0], p.flap_range));
    joints.push(revolute(FLAP_SPLIT_JOINT, [0.0, 0.0, 1.0], p.split_range));
    joints.push(revolute(&g_ids.swivel_joint, [1.0, 0.0, 0.0], p.swivel_range));

    // ── Solving sequence ─────────────────────────────────────────────────────
    // The three closures (strut 1 ↔ lug 1, strut 2 ↔ lug 2, lever ↔ hinge 2) are
    // strongly coupled because the split axis is offset from the hinge line, so
    // they are closed simultaneously by one Gauss-Newton step per iteration.
    let whole = vec![f_ids.panel.clone(), g_ids.panel.clone(), g_ids.lever.clone()];
    let pairs = vec![pair(&f_ids.strut_end, &f_ids.lug), pair(&g_ids.strut_end, &g_ids.lug), pair(&g_ids.lever_end, &g_ids.hinge)];
    let lj = |joint: &str, pivot: &str, bodies: Vec<String>| LoopJoint {
        joint_id: joint.into(),
        pivot_node: pivot.into(),
        moving_bodies: bodies,
    };
    let mut loop_joints = Vec::new();
    for id in [&f_ids, &g_ids] {
        loop_joints.push(lj(&id.strut_joint, &id.strut_top, vec![id.strut.clone()]));
        loop_joints.push(lj(&id.strut_tilt_joint, &id.strut_top, vec![id.strut.clone()]));
    }
    for j in &f_ids.spherical_joints {
        loop_joints.push(lj(j, &f_ids.hinge, whole.clone()));
    }
    loop_joints.push(lj(FLAP_SPLIT_JOINT, FLAP_SPLIT_NODE, vec![g_ids.panel.clone(), g_ids.lever.clone()]));
    loop_joints.push(lj(&g_ids.swivel_joint, &g_ids.lever_pivot, vec![g_ids.lever.clone()]));
    let sequence = vec![single_loop(
        Condition::AllDistancesLessThan { pairs: pairs.clone(), threshold: p.tolerance },
        Operation::CloseLoops { joints: loop_joints, pairs, damping: Some(p.damping) },
    )];

    Ok(MechanismDefinition {
        name: p.name.clone(),
        description: p.description.clone(),
        system: SystemDef { bodies, global_nodes: vec![], joints },
        actuators,
        sequence,
        poses: vec![],
    })
}
