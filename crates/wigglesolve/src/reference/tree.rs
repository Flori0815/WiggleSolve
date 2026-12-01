//! Independent reference solver in the style of SolidCraft's assembly joint
//! solver (see `least_squares.rs` for origin and licence):
//!
//! 1. Every joint use of the definition (actuator, output, solver step) is one
//!    degree of freedom acting about its pivot frame on a set of bodies. Uses
//!    moving the same bodies form one joint; each joint hangs below the joint
//!    whose body set is the smallest strict superset of its own — a spanning
//!    tree out from the fixed bodies.
//! 2. Bodies are placed along the tree for given values.
//! 3. The node pairs of the loop conditions are the closures; closures sharing
//!    no free value are solved as separate groups by bounded Levenberg–Marquardt.
//!
//! It uses none of WiggleSolve's sequence (step order, damping, CCD).

use indexmap::IndexMap;

use super::least_squares::{jacobian, largest, least_squares};
use crate::definition::{build_system, MechanismDefinition, Operation};
use crate::math::{linalg, Mat4, Vec3};
use crate::model::JointType;

#[derive(Clone, Debug)]
struct Dof {
    /// `act:<id>` for driven values, `joint:<id>` for free ones.
    key: String,
    kind: JointType,
    axis: [f64; 3],
    pivot: Mat4,
    pivot_inv: Mat4,
    ratio: f64,
}

#[derive(Clone, Debug)]
struct TreeJoint {
    bodies: Vec<String>,
    children: Vec<String>,
    parent: Option<String>,
    dofs: Vec<Dof>,
}

#[derive(Clone, Debug)]
struct Group {
    vars: Vec<String>,
    pairs: Vec<(String, String)>,
}

/// Result of one reference solve.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TreeSolution {
    pub converged: bool,
    pub iterations: usize,
    /// Largest closure gap.
    pub residual: f64,
    /// Free values minus the rank of the closure Jacobian; above 0 the pose is not unique.
    pub mobility: usize,
    /// Largest row sum of |J_nodes (JᵀJ)⁻¹ Jᵀ|: how far a closure gap moves any node.
    pub amplification: f64,
    pub bodies: IndexMap<String, Mat4>,
    pub nodes: IndexMap<String, Vec3>,
}

#[derive(Clone, Debug)]
pub struct TreeSolver {
    joints: Vec<TreeJoint>,
    ref_bodies: IndexMap<String, Mat4>,
    ref_bodies_inv: IndexMap<String, Mat4>,
    /// Node → (body, position in the body frame) or (None, world position).
    nodes: IndexMap<String, (Option<String>, Vec3)>,
    free_keys: Vec<String>,
    bounds: IndexMap<String, (f64, f64)>,
    groups: Vec<Group>,
    tolerance: f64,
    values: IndexMap<String, f64>,
    initial: IndexMap<String, f64>,
}

fn sorted_key(bodies: &[String]) -> Vec<String> {
    let mut k = bodies.to_vec();
    k.sort();
    k
}

impl TreeSolver {
    /// `initial`: joint (`joint:<id>`) and actuator (`act:<id>`) values in the definition's pose.
    pub fn new(def: &MechanismDefinition, initial: IndexMap<String, f64>) -> TreeSolver {
        let system = build_system(def);
        let mut ref_bodies = IndexMap::new();
        let mut ref_bodies_inv = IndexMap::new();
        for (id, b) in &system.bodies {
            ref_bodies.insert(id.clone(), b.transform);
            ref_bodies_inv.insert(id.clone(), b.transform.invert_rigid());
        }
        let nodes: IndexMap<String, (Option<String>, Vec3)> = system
            .nodes
            .iter()
            .map(|(id, n)| {
                let world = n.absolute.position();
                let local = match &n.body {
                    Some(b) => ref_bodies_inv[b].transform_point(world),
                    None => world,
                };
                (id.clone(), (n.body.clone(), local))
            })
            .collect();

        // Joint uses → degrees of freedom, grouped by the bodies they move.
        let mut by_set: IndexMap<Vec<String>, (Vec<String>, Vec<Dof>)> = IndexMap::new();
        let mut bounds = IndexMap::new();
        let mut add = |bodies: &[String], key: String, kind: JointType, axis: [f64; 3], ratio: f64, pivot_node: &str| {
            let Some(pivot) = system.nodes.get(pivot_node).map(|n| n.absolute) else { return };
            if bodies.is_empty() {
                return;
            }
            let entry = by_set.entry(sorted_key(bodies)).or_insert_with(|| (bodies.to_vec(), Vec::new()));
            if !entry.1.iter().any(|d| d.key == key && d.ratio == ratio && d.pivot == pivot) {
                entry.1.push(Dof { key, kind, axis, pivot, pivot_inv: pivot.invert_rigid(), ratio });
            }
        };
        for a in &def.actuators {
            add(&a.moving_bodies, format!("act:{}", a.id), a.kind, a.axis.vector(), 1.0, &a.pivot_node);
            for o in &a.outputs {
                add(&o.moving_bodies, format!("act:{}", a.id), a.kind, a.axis.vector(), o.ratio.unwrap_or(1.0), &o.pivot_node);
            }
        }
        let joint_defs: IndexMap<&str, _> = def.system.joints.iter().map(|j| (j.id.as_str(), j)).collect();
        let mut solver_use = |joint_id: &str, pivot: &str, bodies: &[String]| {
            let Some(j) = joint_defs.get(joint_id) else { return };
            bounds.insert(format!("joint:{joint_id}"), (j.limits[0], j.limits[1]));
            let axis = Vec3::from_array(j.axis).normalize().to_array();
            add(bodies, format!("joint:{joint_id}"), j.kind, axis, 1.0, pivot);
        };
        for op in def.sequence.iter().flat_map(|l| &l.steps).map(|s| &s.operation) {
            match op {
                Operation::AlignNode { joint_id, pivot_node, moving_bodies, .. } => solver_use(joint_id, pivot_node, moving_bodies),
                Operation::CloseLoops { joints, .. } => {
                    joints.iter().for_each(|j| solver_use(&j.joint_id, &j.pivot_node, &j.moving_bodies))
                }
            }
        }

        // Spanning tree: each joint below the smallest strict superset of its bodies.
        let mut entries: Vec<(Vec<String>, Vec<String>, Vec<Dof>)> = by_set.into_iter().map(|(k, (b, d))| (k, b, d)).collect();
        entries.sort_by_key(|e| std::cmp::Reverse(e.1.len()));
        let is_superset = |big: &[String], small: &[String]| big.len() > small.len() && small.iter().all(|b| big.contains(b));
        let parent_entry: Vec<Option<usize>> = entries
            .iter()
            .map(|e| {
                let mut candidates: Vec<usize> = (0..entries.len()).filter(|&o| is_superset(&entries[o].1, &e.1)).collect();
                candidates.sort_by_key(|&o| entries[o].1.len());
                candidates.first().copied()
            })
            .collect();
        let children: Vec<Vec<String>> = (0..entries.len())
            .map(|i| {
                let below: Vec<&String> = (0..entries.len()).filter(|&o| parent_entry[o] == Some(i)).flat_map(|o| &entries[o].1).collect();
                entries[i].1.iter().filter(|b| !below.contains(b)).cloned().collect()
            })
            .collect();
        let body_at = |frame: &Mat4, candidates: &[String]| -> Option<String> {
            let p = frame.position();
            nodes.values().find_map(|(body, local)| {
                let body = body.as_ref().filter(|b| candidates.contains(b))?;
                (ref_bodies[body].transform_point(*local).distance(p) < 1e-6).then(|| body.clone())
            })
        };
        let joints: Vec<TreeJoint> = (0..entries.len())
            .map(|i| {
                let parent =
                    parent_entry[i].and_then(|p| body_at(&entries[i].2[0].pivot, &children[p]).or_else(|| children[p].first().cloned()));
                TreeJoint { bodies: entries[i].1.clone(), children: children[i].clone(), parent, dofs: entries[i].2.clone() }
            })
            .collect();

        // Closures and their independent groups.
        let mut pairs: Vec<(String, String)> = Vec::new();
        let mut thresholds = Vec::new();
        for lp in &def.sequence {
            thresholds.push(lp.condition.threshold());
            for p in lp.condition.pairs() {
                if nodes.contains_key(&p.0) && nodes.contains_key(&p.1) && !pairs.contains(&p) {
                    pairs.push(p);
                }
            }
        }
        let tolerance = if thresholds.is_empty() { 1e-6 } else { thresholds.iter().cloned().fold(f64::INFINITY, f64::min) / 2.0 };
        let mut free_keys: Vec<String> = Vec::new();
        for d in joints.iter().flat_map(|j| &j.dofs) {
            if d.key.starts_with("joint:") && !free_keys.contains(&d.key) {
                free_keys.push(d.key.clone());
            }
        }
        let mut values: IndexMap<String, f64> = free_keys.iter().map(|k| (k.clone(), initial.get(k).copied().unwrap_or(0.0))).collect();
        for (k, v) in &initial {
            if k.starts_with("act:") {
                values.insert(k.clone(), *v);
            }
        }
        let mut solver =
            TreeSolver { joints, ref_bodies, ref_bodies_inv, nodes, free_keys, bounds, groups: Vec::new(), tolerance, values, initial };
        solver.groups = solver.group_closures(&pairs);
        solver
    }

    /// Closures sharing a free value are solved together (SolidCraft's loop groups).
    fn group_closures(&self, pairs: &[(String, String)]) -> Vec<Group> {
        let vars_of = |pair: &(String, String)| -> Vec<String> {
            self.free_keys
                .iter()
                .filter(|k| {
                    let moved: Vec<&String> =
                        self.joints.iter().filter(|j| j.dofs.iter().any(|d| &d.key == *k)).flat_map(|j| &j.bodies).collect();
                    [&pair.0, &pair.1].iter().any(|n| self.nodes[n.as_str()].0.as_ref().is_some_and(|b| moved.contains(&b)))
                })
                .cloned()
                .collect()
        };
        let mut groups: Vec<Group> = Vec::new();
        for pair in pairs {
            let mut group = Group { vars: vars_of(pair), pairs: vec![pair.clone()] };
            while let Some(i) = groups.iter().position(|g| g.vars.iter().any(|v| group.vars.contains(v))) {
                let other = groups.remove(i);
                let mut vars = group.vars.clone();
                for v in other.vars {
                    if !vars.contains(&v) {
                        vars.push(v);
                    }
                }
                let mut merged_pairs = other.pairs;
                merged_pairs.extend(group.pairs);
                group = Group { vars, pairs: merged_pairs };
            }
            groups.push(group);
        }
        groups
    }

    /// World transform of every body for the given values (forward kinematics along the tree).
    pub fn place(&self, values: &IndexMap<String, f64>) -> IndexMap<String, Mat4> {
        let mut placed = self.ref_bodies.clone();
        for j in &self.joints {
            let mut motion = Mat4::IDENTITY;
            for d in &j.dofs {
                let s = (values.get(&d.key).copied().unwrap_or(0.0) - self.initial.get(&d.key).copied().unwrap_or(0.0)) * d.ratio;
                let local = match d.kind {
                    JointType::Revolute => Mat4::rotation(d.axis, s),
                    JointType::Prismatic => Mat4::translation(d.axis[0] * s, d.axis[1] * s, d.axis[2] * s),
                };
                motion = motion.mul(&d.pivot.mul(&local).mul(&d.pivot_inv));
            }
            let carry = j.parent.as_ref().map_or(Mat4::IDENTITY, |p| placed[p].mul(&self.ref_bodies_inv[p]));
            let delta = carry.mul(&motion);
            for b in &j.children {
                let t = delta.mul(&self.ref_bodies[b]);
                placed.insert(b.clone(), t);
            }
        }
        placed
    }

    fn node_positions(&self, bodies: &IndexMap<String, Mat4>) -> IndexMap<String, Vec3> {
        self.nodes
            .iter()
            .map(|(id, (body, local))| (id.clone(), body.as_ref().map_or(*local, |b| bodies[b].transform_point(*local))))
            .collect()
    }

    fn gaps(&self, values: &IndexMap<String, f64>, pairs: &[(String, String)]) -> Vec<f64> {
        let nodes = self.node_positions(&self.place(values));
        pairs.iter().flat_map(|(a, b)| nodes[a].sub(nodes[b]).to_array()).collect()
    }

    fn gap_amplification(&self, g: &Group, x: &[f64], closure: &[Vec<f64>]) -> f64 {
        let n = x.len();
        let ids: Vec<&String> = self.nodes.keys().collect();
        let mut nodes_at = |xs: &[f64]| {
            let mut values = self.values.clone();
            for (v, xi) in g.vars.iter().zip(xs) {
                values.insert(v.clone(), *xi);
            }
            let pos = self.node_positions(&self.place(&values));
            Some(ids.iter().flat_map(|id| pos[id.as_str()].to_array()).collect::<Vec<f64>>())
        };
        let Some(jn) = jacobian(&mut nodes_at, x, ids.len() * 3) else { return 0.0 };
        let jtj: Vec<Vec<f64>> = (0..n).map(|a| (0..n).map(|b| closure.iter().map(|row| row[a] * row[b]).sum()).collect()).collect();
        let pinv: Vec<Vec<f64>> = closure.iter().filter_map(|row| linalg::solve(&jtj, row)).collect();
        (0..ids.len() * 3)
            .map(|i| pinv.iter().map(|col| col.iter().enumerate().map(|(k, v)| jn[i * n + k] * v).sum::<f64>().abs()).sum::<f64>())
            .fold(0.0, f64::max)
    }

    /// Solves for the given actuator values, moving from the previous ones in steps of
    /// at most `max_step` of each actuator's `travel` so the closures stay on their branch.
    pub fn solve(&mut self, actuators: &[(String, f64)], travel: &IndexMap<String, f64>, max_step: f64) -> TreeSolution {
        let target: Vec<(String, f64)> = actuators.iter().map(|(id, v)| (format!("act:{id}"), *v)).collect();
        let mut steps = 1usize;
        for (key, to) in &target {
            let span = travel.get(&key[4..]).copied().unwrap_or(0.0);
            if span > 0.0 {
                let from = self.values.get(key).copied().unwrap_or(0.0);
                steps = steps.max(((to - from).abs() / (span * max_step)).ceil() as usize);
            }
        }
        let from = self.values.clone();
        let (mut iterations, mut converged, mut mobility, mut amplification) = (0, true, 0, 0.0f64);
        for k in 1..=steps {
            for (key, to) in &target {
                let start = from.get(key).copied().unwrap_or(0.0);
                self.values.insert(key.clone(), start + (to - start) * k as f64 / steps as f64);
            }
            converged = true;
            mobility = 0;
            amplification = 0.0;
            for gi in 0..self.groups.len() {
                let g = self.groups[gi].clone();
                let mut x: Vec<f64> = g.vars.iter().map(|v| self.values.get(v).copied().unwrap_or(0.0)).collect();
                let bounds: Vec<(f64, f64)> =
                    g.vars.iter().map(|v| self.bounds.get(v).copied().unwrap_or((f64::NEG_INFINITY, f64::INFINITY))).collect();
                let base = self.values.clone();
                let mut gaps_at = |xs: &[f64]| {
                    let mut values = base.clone();
                    for (v, xi) in g.vars.iter().zip(xs) {
                        values.insert(v.clone(), *xi);
                    }
                    Some(self.gaps(&values, &g.pairs))
                };
                let result = least_squares(&mut gaps_at, &mut x, &bounds, self.tolerance);
                let final_rows = if k == steps { jacobian(&mut gaps_at, &x, g.pairs.len() * 3) } else { None };
                for (v, xi) in g.vars.iter().zip(&x) {
                    self.values.insert(v.clone(), *xi);
                }
                iterations += result.iterations;
                converged &= result.converged;
                if let Some(jac) = final_rows {
                    let n = x.len();
                    let rows: Vec<Vec<f64>> = (0..g.pairs.len() * 3).map(|i| jac[i * n..(i + 1) * n].to_vec()).collect();
                    let free = n - linalg::rank(&rows, 1e-6);
                    mobility += free;
                    if free == 0 {
                        amplification = amplification.max(self.gap_amplification(&g, &x, &rows));
                    }
                }
            }
        }
        let bodies = self.place(&self.values);
        let all_pairs: Vec<(String, String)> = self.groups.iter().flat_map(|g| g.pairs.clone()).collect();
        let residual = largest(&self.gaps(&self.values, &all_pairs));
        let nodes = self.node_positions(&bodies);
        TreeSolution { converged, iterations, residual, mobility, amplification, bodies, nodes }
    }
}
