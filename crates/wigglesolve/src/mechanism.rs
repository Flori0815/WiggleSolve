//! A complete, runnable mechanism: system, actuators, solving sequence and poses.

use indexmap::IndexMap;
use serde::{Deserialize, Serialize};

use crate::definition::{build_system, parse_definition, serialize, ActuatorDef, LoopDef, MechanismDefinition, Operation, PoseDef};
use crate::model::{Joint, JointType, Snapshot, System};
use crate::{solver, Error};

/// Outcome of running the solving sequence.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SolveResult {
    pub converged: bool,
    /// Set when the sequence could not run (e.g. it references a missing node).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    /// When not converged: solver joints that ended at one of their limits.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints_at_limit: Vec<String>,
}

/// Where a joint acts: its axis (in the pivot node's frame) at a pivot node.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct JointFrame {
    pub joint_id: String,
    #[serde(rename = "type")]
    pub kind: JointType,
    pub axis: [f64; 3],
    pub pivot_node: String,
    /// `actuator` for manual drives, `solver` for joints moved by the sequence.
    pub role: &'static str,
}

/// Slider range when an actuator has no finite joint limits.
pub fn default_drive_range(kind: JointType) -> [f64; 2] {
    match kind {
        JointType::Revolute => [-std::f64::consts::PI, std::f64::consts::PI],
        JointType::Prismatic => [-1.0, 1.0],
    }
}

/// Name of the built-in pose with every actuator at 0.
pub const NEUTRAL_POSE: &str = "Neutral";

/// Largest actuator move (fraction of its travel) solved in one go; larger moves
/// are followed in steps so closed loops stay on their assembly branch.
pub const MAX_STEP_FRACTION: f64 = 0.05;

/// Lifecycle: build or edit the definition, `start_simulation` freezes its
/// pose, `drive` actuators, `stop_simulation` returns to the definition pose.
#[derive(Clone, Debug, Default)]
pub struct Mechanism {
    pub system: System,
    pub name: String,
    pub description: String,
    pub actuators: Vec<ActuatorDef>,
    pub sequence: Vec<LoopDef>,
    pub poses: Vec<PoseDef>,
    drive_values: IndexMap<String, f64>,
    definition_pose: Option<Snapshot>,
}

impl Mechanism {
    pub fn from_json(json: &str) -> Result<Mechanism, Error> {
        Ok(Mechanism::from_definition(&parse_definition(json)?))
    }

    /// Builds a mechanism from a validated definition (see [`MechanismDefinition::validate`]).
    pub fn from_definition(def: &MechanismDefinition) -> Mechanism {
        Mechanism {
            system: build_system(def),
            name: def.name.clone(),
            description: def.description.clone(),
            actuators: def.actuators.clone(),
            sequence: def.sequence.clone(),
            poses: def.poses.clone(),
            ..Mechanism::default()
        }
    }

    /// The mechanism as a definition, in its current pose (body placements explicit).
    pub fn to_definition(&self) -> MechanismDefinition {
        serialize((&self.name, &self.description), &self.system, &self.actuators, &self.sequence, &self.poses)
    }

    // ── Actuators ────────────────────────────────────────────────────────────

    pub fn actuator(&self, id: &str) -> Option<&ActuatorDef> {
        self.actuators.iter().find(|a| a.id == id)
    }

    /// Drive range: the finite limits of the joint sharing the actuator's id, else the default range.
    pub fn actuator_limits(&self, id: &str) -> [f64; 2] {
        let fallback = default_drive_range(self.actuator(id).map_or(JointType::Revolute, |a| a.kind));
        match self.system.joints.get(id) {
            Some(j) => [
                if j.limits[0].is_finite() { j.limits[0] } else { fallback[0] },
                if j.limits[1].is_finite() { j.limits[1] } else { fallback[1] },
            ],
            None => fallback,
        }
    }

    /// Sets an actuator's drive range (writes or creates the joint sharing its id).
    pub fn set_actuator_limits(&mut self, id: &str, limits: [f64; 2]) -> Result<(), Error> {
        let a = self.actuator(id).ok_or_else(|| Error::Unknown(format!("Unknown actuator \"{id}\"")))?.clone();
        let ordered = [limits[0].min(limits[1]), limits[0].max(limits[1])];
        match self.system.joints.get_mut(id) {
            Some(j) => j.limits = ordered,
            None => {
                self.system.joints.insert(id.to_string(), Joint::new(id, a.kind, a.axis.vector(), ordered));
            }
        }
        Ok(())
    }

    pub fn actuator_value(&self, id: &str) -> f64 {
        self.drive_values.get(id).copied().unwrap_or(0.0)
    }

    /// Moves an actuator to an absolute value (clamped to its range) by rigidly
    /// moving its bodies about its pivot, and each output about its own pivot.
    /// Returns the value applied. Does not solve.
    pub fn set_actuator_value(&mut self, id: &str, value: f64) -> Result<f64, Error> {
        let a = self.actuator(id).ok_or_else(|| Error::Unknown(format!("Unknown actuator \"{id}\"")))?.clone();
        let [lo, hi] = self.actuator_limits(id);
        let target = value.max(lo).min(hi);
        if !self.system.nodes.contains_key(&a.pivot_node) {
            return Ok(self.actuator_value(id));
        }
        let drive = Joint::new(id, a.kind, a.axis.vector(), [f64::NEG_INFINITY, f64::INFINITY]);
        let delta = target - self.actuator_value(id);
        self.system.apply_joint_delta(&drive, &a.pivot_node, &a.moving_bodies, delta);
        for o in &a.outputs {
            if self.system.nodes.contains_key(&o.pivot_node) {
                self.system.apply_joint_delta(&drive, &o.pivot_node, &o.moving_bodies, delta * o.ratio.unwrap_or(1.0));
            }
        }
        self.drive_values.insert(id.to_string(), target);
        Ok(target)
    }

    // ── Solving ──────────────────────────────────────────────────────────────

    fn solver_joints(&self) -> Vec<String> {
        let mut ids: Vec<String> = Vec::new();
        for op in self.sequence.iter().flat_map(|l| &l.steps).map(|s| &s.operation) {
            let used: Vec<&String> = match op {
                Operation::AlignNode { joint_id, .. } => vec![joint_id],
                Operation::CloseLoops { joints, .. } => joints.iter().map(|j| &j.joint_id).collect(),
            };
            for id in used {
                if !ids.contains(id) {
                    ids.push(id.clone());
                }
            }
        }
        ids
    }

    /// Runs the solving sequence. Errors are reported in the result.
    pub fn solve(&mut self) -> SolveResult {
        match solver::execute(&mut self.system, &self.sequence) {
            Ok(true) => SolveResult { converged: true, ..SolveResult::default() },
            Ok(false) => SolveResult {
                converged: false,
                error: None,
                joints_at_limit: self
                    .solver_joints()
                    .into_iter()
                    .filter(|id| self.system.joints.get(id).is_some_and(|j| j.limits.iter().any(|l| (j.value - l).abs() < 1e-9)))
                    .collect(),
            },
            Err(e) => SolveResult { converged: false, error: Some(e.to_string()), joints_at_limit: Vec::new() },
        }
    }

    /// Drives several actuators to targets together, in steps of at most
    /// [`MAX_STEP_FRACTION`] of each travel, solving after each step.
    pub fn drive_to(&mut self, targets: &[(String, f64)]) -> Result<SolveResult, Error> {
        let mut steps = 1usize;
        let mut plan = Vec::new();
        for (id, target) in targets {
            if self.actuator(id).is_none() {
                return Err(Error::Unknown(format!("Unknown actuator \"{id}\"")));
            }
            let [lo, hi] = self.actuator_limits(id);
            let from = self.actuator_value(id);
            let to = target.max(lo).min(hi);
            if hi > lo {
                steps = steps.max(((to - from).abs() / ((hi - lo) * MAX_STEP_FRACTION)).ceil() as usize);
            }
            plan.push((id.clone(), from, to));
        }
        let mut result = SolveResult { converged: true, ..SolveResult::default() };
        for k in 1..=steps {
            for (id, from, to) in &plan {
                self.set_actuator_value(id, from + (to - from) * k as f64 / steps as f64)?;
            }
            result = self.solve();
            if result.error.is_some() {
                return Ok(result);
            }
        }
        Ok(result)
    }

    /// Sets one actuator and re-solves.
    pub fn drive(&mut self, id: &str, value: f64) -> Result<SolveResult, Error> {
        self.drive_to(&[(id.to_string(), value)])
    }

    // ── Groups ───────────────────────────────────────────────────────────────

    /// Actuator groups in order of first appearance, with their member ids.
    pub fn actuator_groups(&self) -> Vec<(String, Vec<String>)> {
        let mut groups: IndexMap<String, Vec<String>> = IndexMap::new();
        for a in &self.actuators {
            if let Some(g) = &a.group {
                groups.entry(g.clone()).or_default().push(a.id.clone());
            }
        }
        groups.into_iter().collect()
    }

    /// Mean position of a group's actuators as a fraction (0–1) of their travel.
    pub fn group_fraction(&self, group: &str) -> f64 {
        let fractions: Vec<f64> = self
            .actuators
            .iter()
            .filter(|a| a.group.as_deref() == Some(group))
            .map(|a| {
                let [lo, hi] = self.actuator_limits(&a.id);
                if hi > lo {
                    (self.actuator_value(&a.id) - lo) / (hi - lo)
                } else {
                    0.0
                }
            })
            .collect();
        if fractions.is_empty() {
            0.0
        } else {
            fractions.iter().sum::<f64>() / fractions.len() as f64
        }
    }

    /// Moves every actuator of a group to `fraction` (0–1) of its own travel.
    pub fn drive_group(&mut self, group: &str, fraction: f64) -> Result<SolveResult, Error> {
        let f = fraction.clamp(0.0, 1.0);
        let targets: Vec<(String, f64)> = self
            .actuators
            .iter()
            .filter(|a| a.group.as_deref() == Some(group))
            .map(|a| {
                let [lo, hi] = self.actuator_limits(&a.id);
                (a.id.clone(), lo + f * (hi - lo))
            })
            .collect();
        self.drive_to(&targets)
    }

    // ── Poses ────────────────────────────────────────────────────────────────

    /// Actuator values of a pose; actuators it does not list (or the neutral pose) are at 0.
    pub fn pose_values(&self, name: &str) -> Vec<(String, f64)> {
        let pose = self.poses.iter().find(|p| p.name == name);
        self.actuators.iter().map(|a| (a.id.clone(), pose.and_then(|p| p.values.get(&a.id)).copied().unwrap_or(0.0))).collect()
    }

    /// Saves the current actuator values as a pose (replacing one of that name);
    /// without a name the next free "Pose n" is used.
    pub fn capture_pose(&mut self, name: Option<&str>) -> PoseDef {
        let name = match name {
            Some(n) => n.to_string(),
            None => {
                let mut n = self.poses.len() + 1;
                while self.poses.iter().any(|p| p.name == format!("Pose {n}")) {
                    n += 1;
                }
                format!("Pose {n}")
            }
        };
        let pose = PoseDef { name, values: self.actuators.iter().map(|a| (a.id.clone(), self.actuator_value(&a.id))).collect() };
        match self.poses.iter_mut().find(|p| p.name == pose.name) {
            Some(p) => *p = pose.clone(),
            None => self.poses.push(pose.clone()),
        }
        pose
    }

    pub fn rename_pose(&mut self, from: &str, to: &str) -> bool {
        if to.trim().is_empty() || to == NEUTRAL_POSE || self.poses.iter().any(|p| p.name == to) {
            return false;
        }
        match self.poses.iter_mut().find(|p| p.name == from) {
            Some(p) => {
                p.name = to.to_string();
                true
            }
            None => false,
        }
    }

    pub fn remove_pose(&mut self, name: &str) {
        self.poses.retain(|p| p.name != name);
    }

    /// Drives every actuator to `from + t · (to − from)` between two poses and solves.
    pub fn blend_poses(&mut self, from: &str, to: &str, t: f64) -> Result<SolveResult, Error> {
        let a = self.pose_values(from);
        let b = self.pose_values(to);
        let t = t.clamp(0.0, 1.0);
        let targets: Vec<(String, f64)> = a.iter().zip(&b).map(|((id, va), (_, vb))| (id.clone(), va + t * (vb - va))).collect();
        self.drive_to(&targets)
    }

    // ── Definition ↔ simulation ──────────────────────────────────────────────

    pub fn is_simulating(&self) -> bool {
        self.definition_pose.is_some()
    }

    /// Freezes the definition pose, resets the drives and solves.
    pub fn start_simulation(&mut self) -> SolveResult {
        self.definition_pose = Some(Snapshot::capture(&self.system));
        self.drive_values.clear();
        self.solve()
    }

    /// Returns to the pose captured by [`Mechanism::start_simulation`].
    pub fn stop_simulation(&mut self) {
        if let Some(s) = self.definition_pose.take() {
            s.restore(&mut self.system);
        }
        self.drive_values.clear();
    }

    /// Every joint with the pivot it acts about (actuators incl. outputs, then solver steps).
    pub fn joint_frames(&self) -> Vec<JointFrame> {
        let mut frames: Vec<JointFrame> = Vec::new();
        let mut add = |f: JointFrame| {
            if self.system.nodes.contains_key(&f.pivot_node)
                && !frames.iter().any(|x| x.joint_id == f.joint_id && x.pivot_node == f.pivot_node)
            {
                frames.push(f);
            }
        };
        for a in &self.actuators {
            for pivot in std::iter::once(&a.pivot_node).chain(a.outputs.iter().map(|o| &o.pivot_node)) {
                add(JointFrame {
                    joint_id: a.id.clone(),
                    kind: a.kind,
                    axis: a.axis.vector(),
                    pivot_node: pivot.clone(),
                    role: "actuator",
                });
            }
        }
        for op in self.sequence.iter().flat_map(|l| &l.steps).map(|s| &s.operation) {
            let uses: Vec<(&String, &String)> = match op {
                Operation::AlignNode { joint_id, pivot_node, .. } => vec![(joint_id, pivot_node)],
                Operation::CloseLoops { joints, .. } => joints.iter().map(|j| (&j.joint_id, &j.pivot_node)).collect(),
            };
            for (jid, pivot) in uses {
                if let Some(j) = self.system.joints.get(jid) {
                    let l = (j.axis[0] * j.axis[0] + j.axis[1] * j.axis[1] + j.axis[2] * j.axis[2]).sqrt();
                    let l = if l == 0.0 { 1.0 } else { l };
                    add(JointFrame {
                        joint_id: jid.clone(),
                        kind: j.kind,
                        axis: j.axis.map(|v| v / l),
                        pivot_node: pivot.clone(),
                        role: "solver",
                    });
                }
            }
        }
        frames
    }
}
