//! WiggleSolve's solving sequence: loops of explicit steps that run until their conditions hold.

use crate::definition::{Condition, LoopDef, LoopJoint, Operation};
use crate::math::{linalg, Vec3};
use crate::model::System;
use crate::Error;

fn node_position(system: &System, id: &str) -> Result<Vec3, Error> {
    system.position(id).ok_or_else(|| Error::Solve(format!("node {id} not found")))
}

/// Whether every node pair of the condition is within its threshold.
pub fn evaluate(system: &System, condition: &Condition) -> Result<bool, Error> {
    let threshold = condition.threshold();
    for (a, b) in condition.pairs() {
        if node_position(system, &a)?.distance(node_position(system, &b)?) >= threshold {
            return Ok(false);
        }
    }
    Ok(true)
}

/// One CCD step: turn (or slide) the joint so the effector approaches the target.
fn align_node(
    system: &mut System,
    effector: &str,
    target: &str,
    pivot: &str,
    joint_id: &str,
    moving: &[String],
    damping: Option<f64>,
) -> Result<(), Error> {
    let (Some(e), Some(t), Some(p), Some(joint)) = (
        system.position(effector),
        system.position(target),
        system.nodes.get(pivot).map(|n| n.absolute),
        system.joints.get(joint_id).cloned(),
    ) else {
        return Err(Error::Solve("align_node: required elements not found".into()));
    };
    let pivot_pos = p.position();
    let world_axis = p.rotate_vector(Vec3::from_array(joint.axis)).normalize();
    let damping = damping.unwrap_or(0.5);
    let step = match joint.kind {
        crate::model::JointType::Revolute => {
            let (pe, pt) = (e.sub(pivot_pos), t.sub(pivot_pos));
            if pe.length() < 1e-6 || pt.length() < 1e-6 {
                return Ok(());
            }
            let (pe, pt) = (pe.normalize(), pt.normalize());
            let angle = pe.dot(pt).clamp(-1.0, 1.0).acos();
            if angle < 1e-6 {
                return Ok(());
            }
            angle * pe.cross(pt).normalize().dot(world_axis) * damping
        }
        crate::model::JointType::Prismatic => t.sub(e).dot(world_axis) * damping,
    };
    if step.abs() < 1e-8 {
        return Ok(());
    }
    let next = joint.clamp(joint.value + step);
    let applied = next - joint.value;
    if applied.abs() < 1e-8 {
        return Ok(());
    }
    system.joints[joint_id].value = next;
    system.apply_joint_delta(&joint, pivot, moving, applied);
    Ok(())
}

fn gaps(system: &System, pairs: &[(String, String)]) -> Result<Vec<f64>, Error> {
    let mut out = Vec::with_capacity(pairs.len() * 3);
    for (a, b) in pairs {
        let d = node_position(system, a)?.sub(node_position(system, b)?);
        out.extend([d.x, d.y, d.z]);
    }
    Ok(out)
}

const PROBE: f64 = 1e-4;

/// One damped Gauss–Newton (Levenberg–Marquardt) step over `joints` driving every pair together.
fn close_loops(system: &mut System, joints: &[LoopJoint], pairs: &[(String, String)], damping: Option<f64>) -> Result<(), Error> {
    for j in joints {
        if !system.joints.contains_key(&j.joint_id) {
            return Err(Error::Solve(format!("joint {} not found", j.joint_id)));
        }
        if !system.nodes.contains_key(&j.pivot_node) {
            return Err(Error::Solve(format!("node {} not found", j.pivot_node)));
        }
    }
    let r0 = gaps(system, pairs)?;
    let n = joints.len();
    let touched: Vec<String> = {
        let mut ids: Vec<String> = Vec::new();
        for id in joints.iter().flat_map(|j| &j.moving_bodies) {
            if system.bodies.contains_key(id) && !ids.contains(id) {
                ids.push(id.clone());
            }
        }
        ids
    };
    let saved: Vec<_> = touched.iter().map(|id| system.bodies[id].transform).collect();
    let mut jac = vec![vec![0.0; n]; r0.len()];
    for (k, j) in joints.iter().enumerate() {
        let joint = system.joints[&j.joint_id].clone();
        system.apply_joint_delta(&joint, &j.pivot_node, &j.moving_bodies, PROBE);
        let r = gaps(system, pairs)?;
        for (i, v) in r.iter().enumerate() {
            jac[i][k] = (v - r0[i]) / PROBE;
        }
        for (id, t) in touched.iter().zip(&saved) {
            system.bodies[id].transform = *t;
            system.update_body(id);
        }
    }
    let lambda = damping.unwrap_or(1e-3);
    let a: Vec<Vec<f64>> = (0..n)
        .map(|p| (0..n).map(|q| jac.iter().map(|row| row[p] * row[q]).sum::<f64>() + if p == q { lambda * lambda } else { 0.0 }).collect())
        .collect();
    let g: Vec<f64> = (0..n).map(|p| -jac.iter().zip(&r0).map(|(row, r)| row[p] * r).sum::<f64>()).collect();
    let Some(step) = linalg::solve(&a, &g) else { return Ok(()) };
    for (j, delta) in joints.iter().zip(step) {
        let joint = system.joints[&j.joint_id].clone();
        let next = joint.clamp(joint.value + delta);
        let applied = next - joint.value;
        if applied.abs() < 1e-12 {
            continue;
        }
        system.joints[&j.joint_id].value = next;
        system.apply_joint_delta(&joint, &j.pivot_node, &j.moving_bodies, applied);
    }
    Ok(())
}

pub fn apply(system: &mut System, op: &Operation) -> Result<(), Error> {
    match op {
        Operation::AlignNode { effector_node, target_node, pivot_node, joint_id, moving_bodies, damping } => {
            align_node(system, effector_node, target_node, pivot_node, joint_id, moving_bodies, *damping)
        }
        Operation::CloseLoops { joints, pairs, damping } => close_loops(system, joints, pairs, *damping),
    }
}

/// Runs the loops in order; stops at the first loop that does not converge (returns false).
pub fn execute(system: &mut System, sequence: &[LoopDef]) -> Result<bool, Error> {
    for lp in sequence {
        let mut converged = false;
        for i in 0..=lp.max_iterations {
            if evaluate(system, &lp.condition)? {
                converged = true;
                break;
            }
            if i < lp.max_iterations {
                for step in &lp.steps {
                    apply(system, &step.operation)?;
                }
            }
        }
        if !converged {
            return Ok(false);
        }
    }
    Ok(true)
}
