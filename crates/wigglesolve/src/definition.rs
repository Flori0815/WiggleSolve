//! JSON interchange format: schema, validation, building a system, writing it back.
//!
//! All matrices are 16-element column-major arrays (translation at 12, 13, 14).

use indexmap::IndexMap;
use serde::{Deserialize, Serialize};

use crate::math::{Axis, Mat4};
use crate::model::{Body, Joint, JointType, Node, System};
use crate::Error;

/// Definition-time alignment: `axis` of the node points at `target`; optionally
/// `roll_axis` is turned towards `roll_target`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct LookAt {
    pub axis: Axis,
    pub target: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roll_axis: Option<Axis>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roll_target: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct NodeDef {
    pub id: String,
    pub local_transform: Vec<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub look_at: Option<LookAt>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub anchor: bool,
}

/// Triangle mesh in the body frame, for representation only.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeshVisual {
    #[serde(rename = "type")]
    pub kind: MeshKind,
    pub vertices: Vec<f64>,
    pub indices: Vec<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub opacity: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MeshKind {
    Mesh,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct BodyDef {
    pub id: String,
    /// Explicit world placement; omitted = placed by `assemble`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transform: Option<Vec<f64>>,
    pub nodes: Vec<NodeDef>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub visuals: Vec<MeshVisual>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct GlobalNodeDef {
    pub id: String,
    pub absolute_transform: Vec<f64>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub anchor: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointDef {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: JointType,
    pub axis: [f64; 3],
    pub limits: [f64; 2],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct OutputDef {
    pub pivot_node: String,
    pub moving_bodies: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ratio: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ActuatorDef {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: JointType,
    pub axis: Axis,
    pub pivot_node: String,
    pub moving_bodies: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outputs: Vec<OutputDef>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct LoopJoint {
    pub joint_id: String,
    pub pivot_node: String,
    pub moving_bodies: Vec<String>,
}

/// One solving step.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Operation {
    /// Moves one joint so that `effector_node` approaches `target_node` (one CCD step).
    #[serde(rename_all = "camelCase")]
    AlignNode {
        effector_node: String,
        target_node: String,
        pivot_node: String,
        joint_id: String,
        moving_bodies: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        damping: Option<f64>,
    },
    /// One Levenberg–Marquardt step over `joints` closing all `pairs` together.
    CloseLoops {
        joints: Vec<LoopJoint>,
        pairs: Vec<(String, String)>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        damping: Option<f64>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StepKind {
    Operation,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepDef {
    #[serde(rename = "type")]
    pub kind: StepKind,
    pub operation: Operation,
}

/// Loop exit condition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Condition {
    DistanceLessThan {
        #[serde(rename = "nodeA")]
        node_a: String,
        #[serde(rename = "nodeB")]
        node_b: String,
        threshold: f64,
    },
    AllDistancesLessThan {
        pairs: Vec<(String, String)>,
        threshold: f64,
    },
}

impl Condition {
    pub fn pairs(&self) -> Vec<(String, String)> {
        match self {
            Condition::DistanceLessThan { node_a, node_b, .. } => vec![(node_a.clone(), node_b.clone())],
            Condition::AllDistancesLessThan { pairs, .. } => pairs.clone(),
        }
    }
    pub fn threshold(&self) -> f64 {
        match self {
            Condition::DistanceLessThan { threshold, .. } | Condition::AllDistancesLessThan { threshold, .. } => *threshold,
        }
    }
    /// The simplest condition for a list of pairs (one pair → `distance_less_than`).
    pub fn from_pairs(pairs: Vec<(String, String)>, threshold: f64) -> Condition {
        match <[(String, String); 1]>::try_from(pairs) {
            Ok([(node_a, node_b)]) => Condition::DistanceLessThan { node_a, node_b, threshold },
            Err(pairs) => Condition::AllDistancesLessThan { pairs, threshold },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LoopKind {
    Loop,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoopDef {
    #[serde(rename = "type")]
    pub kind: LoopKind,
    pub max_iterations: u32,
    pub condition: Condition,
    pub steps: Vec<StepDef>,
}

/// Named actuator values.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseDef {
    pub name: String,
    pub values: IndexMap<String, f64>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SystemDef {
    pub bodies: Vec<BodyDef>,
    #[serde(default)]
    pub global_nodes: Vec<GlobalNodeDef>,
    pub joints: Vec<JointDef>,
}

/// A complete mechanism: topology, manual drives, solving sequence and saved poses.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MechanismDefinition {
    pub name: String,
    pub description: String,
    pub system: SystemDef,
    pub actuators: Vec<ActuatorDef>,
    pub sequence: Vec<LoopDef>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub poses: Vec<PoseDef>,
}

fn is_false(b: &bool) -> bool {
    !*b
}

// ── Parsing and validation ───────────────────────────────────────────────────

/// Parses and validates definition JSON. Issues name their path: `[system.bodies.0.id] …`.
pub fn parse_definition(json: &str) -> Result<MechanismDefinition, Error> {
    let de = &mut serde_json::Deserializer::from_str(json);
    let def: MechanismDefinition = serde_path_to_error::deserialize(de).map_err(|e| {
        let path = e.path().to_string();
        let path = if path == "." { "<root>".to_string() } else { path };
        Error::Definition(vec![format!("[{path}] {}", e.inner())])
    })?;
    def.validate()?;
    Ok(def)
}

impl MechanismDefinition {
    /// Checks what the types alone do not: matrix sizes, ranges, mesh indices.
    pub fn validate(&self) -> Result<(), Error> {
        let mut issues = Vec::new();
        let mut mat = |path: String, m: &[f64]| {
            if m.len() != 16 {
                issues.push(format!("[{path}] matrix must have 16 values, has {}", m.len()));
            }
        };
        for (b, body) in self.system.bodies.iter().enumerate() {
            if let Some(t) = &body.transform {
                mat(format!("system.bodies.{b}.transform"), t);
            }
            for (n, node) in body.nodes.iter().enumerate() {
                mat(format!("system.bodies.{b}.nodes.{n}.localTransform"), &node.local_transform);
            }
        }
        for (n, node) in self.system.global_nodes.iter().enumerate() {
            mat(format!("system.globalNodes.{n}.absoluteTransform"), &node.absolute_transform);
        }
        for (b, body) in self.system.bodies.iter().enumerate() {
            for (v, vis) in body.visuals.iter().enumerate() {
                let path = format!("system.bodies.{b}.visuals.{v}");
                if vis.vertices.len() % 3 != 0 {
                    issues.push(format!("[{path}.vertices] vertices must be xyz triples"));
                }
                if vis.indices.len() % 3 != 0 {
                    issues.push(format!("[{path}.indices] indices must be triangles"));
                }
                if vis.indices.iter().any(|&i| i as usize >= vis.vertices.len() / 3) {
                    issues.push(format!("[{path}.indices] index out of range"));
                }
                if vis.opacity.is_some_and(|o| !(0.0..=1.0).contains(&o)) {
                    issues.push(format!("[{path}.opacity] opacity must be between 0 and 1"));
                }
            }
        }
        for (l, lp) in self.sequence.iter().enumerate() {
            if lp.condition.threshold() <= 0.0 {
                issues.push(format!("[sequence.{l}.condition.threshold] threshold must be positive"));
            }
            if lp.condition.pairs().is_empty() {
                issues.push(format!("[sequence.{l}.condition.pairs] at least one pair is required"));
            }
            for (s, step) in lp.steps.iter().enumerate() {
                let path = format!("sequence.{l}.steps.{s}.operation");
                match &step.operation {
                    Operation::AlignNode { damping: Some(d), .. } if !(*d > 0.0 && *d <= 1.0) => {
                        issues.push(format!("[{path}.damping] damping must be in (0, 1]"));
                    }
                    Operation::CloseLoops { joints, pairs, damping } => {
                        if joints.is_empty() {
                            issues.push(format!("[{path}.joints] at least one joint is required"));
                        }
                        if pairs.is_empty() {
                            issues.push(format!("[{path}.pairs] at least one pair is required"));
                        }
                        if damping.is_some_and(|d| d < 0.0) {
                            issues.push(format!("[{path}.damping] damping must not be negative"));
                        }
                    }
                    _ => {}
                }
            }
        }
        if issues.is_empty() {
            Ok(())
        } else {
            Err(Error::Definition(issues))
        }
    }
}

// ── Building ─────────────────────────────────────────────────────────────────

fn matrix(v: &[f64]) -> Mat4 {
    Mat4::from_slice(v).unwrap_or_default()
}

/// Places every actuated body at the pivot of its most specific actuator so that
/// its node `localTransform`s are relative to that pivot. Bodies no actuator
/// moves, and explicitly placed bodies, are the roots of the placement.
pub fn assemble(system: &mut System, actuators: &[ActuatorDef], explicitly_placed: &[String]) {
    let moving: std::collections::HashSet<&str> = actuators.iter().flat_map(|a| a.moving_bodies.iter().map(String::as_str)).collect();
    let mut positioned: std::collections::HashSet<String> =
        system.bodies.keys().filter(|id| !moving.contains(id.as_str()) || explicitly_placed.contains(id)).cloned().collect();
    for id in positioned.clone() {
        system.update_body(&id);
    }
    let mut progress = true;
    while progress {
        progress = false;
        let ids: Vec<String> = system.bodies.keys().cloned().collect();
        for body in ids {
            if positioned.contains(&body) {
                continue;
            }
            let best = actuators
                .iter()
                .filter(|a| a.moving_bodies.contains(&body))
                .filter(|a| system.body_of(&a.pivot_node).is_some_and(|pb| positioned.contains(pb)))
                .fold(None::<&ActuatorDef>, |best, a| match best {
                    Some(b) if b.moving_bodies.len() <= a.moving_bodies.len() => Some(b),
                    _ => Some(a),
                });
            let Some(best) = best else { continue };
            let p = system.nodes[&best.pivot_node].absolute.position();
            system.bodies[&body].transform = Mat4::translation(p.x, p.y, p.z);
            system.update_body(&body);
            positioned.insert(body);
            progress = true;
        }
    }
}

/// Builds bodies, nodes and joints of a definition and runs the initial assembly.
pub fn build_system(def: &MechanismDefinition) -> System {
    let mut s = System::default();
    let mut explicit = Vec::new();
    for b in &def.system.bodies {
        if b.transform.is_some() {
            explicit.push(b.id.clone());
        }
        for n in &b.nodes {
            s.nodes.insert(
                n.id.clone(),
                Node {
                    id: n.id.clone(),
                    body: Some(b.id.clone()),
                    local: matrix(&n.local_transform),
                    absolute: Mat4::IDENTITY,
                    anchor: n.anchor,
                    look_at: n.look_at.clone(),
                },
            );
        }
        s.bodies.insert(
            b.id.clone(),
            Body {
                id: b.id.clone(),
                transform: b.transform.as_deref().map_or(Mat4::IDENTITY, matrix),
                nodes: b.nodes.iter().map(|n| n.id.clone()).collect(),
                visuals: b.visuals.clone(),
            },
        );
    }
    for n in &def.system.global_nodes {
        let m = matrix(&n.absolute_transform);
        s.nodes.insert(n.id.clone(), Node { id: n.id.clone(), body: None, local: m, absolute: m, anchor: n.anchor, look_at: None });
    }
    for j in &def.system.joints {
        s.joints.insert(j.id.clone(), Joint::new(&j.id, j.kind, j.axis, j.limits));
    }
    assemble(&mut s, &def.actuators, &explicit);
    s.update_all();
    // Look-at alignments, in definition order, once the bodies are placed.
    let aligned: Vec<String> = s.nodes.values().filter(|n| n.look_at.is_some()).map(|n| n.id.clone()).collect();
    for id in aligned {
        s.apply_look_at(&id);
    }
    s
}

// ── Writing back ─────────────────────────────────────────────────────────────

const UNBOUNDED: f64 = 1e6;

fn round(v: f64) -> f64 {
    let r = (v * 1e6).round() / 1e6;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn finite(v: f64) -> f64 {
    if v.is_finite() {
        round(v)
    } else {
        v.signum() * UNBOUNDED
    }
}

/// Converts a live system back into a definition. Body placements are written
/// explicitly so it reloads in exactly this pose; infinite limits become ±1e6.
pub fn serialize(
    meta: (&str, &str),
    system: &System,
    actuators: &[ActuatorDef],
    sequence: &[LoopDef],
    poses: &[PoseDef],
) -> MechanismDefinition {
    let arr = |m: &Mat4| m.0.iter().map(|v| round(*v)).collect::<Vec<f64>>();
    MechanismDefinition {
        name: meta.0.to_string(),
        description: meta.1.to_string(),
        system: SystemDef {
            bodies: system
                .bodies
                .values()
                .map(|b| BodyDef {
                    id: b.id.clone(),
                    transform: Some(arr(&b.transform)),
                    nodes: b
                        .nodes
                        .iter()
                        .filter_map(|id| system.nodes.get(id))
                        .map(|n| NodeDef { id: n.id.clone(), local_transform: arr(&n.local), look_at: n.look_at.clone(), anchor: n.anchor })
                        .collect(),
                    visuals: b.visuals.clone(),
                })
                .collect(),
            global_nodes: system
                .nodes
                .values()
                .filter(|n| n.body.is_none())
                .map(|n| GlobalNodeDef { id: n.id.clone(), absolute_transform: arr(&n.absolute), anchor: n.anchor })
                .collect(),
            joints: system
                .joints
                .values()
                .map(|j| JointDef { id: j.id.clone(), kind: j.kind, axis: j.axis.map(round), limits: j.limits.map(finite) })
                .collect(),
        },
        actuators: actuators.to_vec(),
        sequence: sequence.to_vec(),
        poses: poses.to_vec(),
    }
}
