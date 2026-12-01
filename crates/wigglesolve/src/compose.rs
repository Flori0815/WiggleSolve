//! Combining generated mechanisms into one definition.

use indexmap::IndexMap;

use crate::definition::{Condition, LoopDef, MechanismDefinition, Operation, PoseDef};
use crate::Error;

/// Prefixes every id (bodies, nodes, joints, actuators) and every reference to
/// them, so several generated mechanisms can be merged into one.
pub fn prefix_definition(def: &MechanismDefinition, prefix: &str) -> MechanismDefinition {
    let p = Prefix(prefix);
    let mut d = def.clone();
    for b in &mut d.system.bodies {
        p.id(&mut b.id);
        b.nodes.iter_mut().for_each(|n| p.id(&mut n.id));
    }
    d.system.global_nodes.iter_mut().for_each(|n| p.id(&mut n.id));
    d.system.joints.iter_mut().for_each(|j| p.id(&mut j.id));
    for a in &mut d.actuators {
        p.id(&mut a.id);
        p.id(&mut a.pivot_node);
        p.ids(&mut a.moving_bodies);
        for o in &mut a.outputs {
            p.id(&mut o.pivot_node);
            p.ids(&mut o.moving_bodies);
        }
    }
    d.sequence.iter_mut().for_each(|l| p.lp(l));
    for pose in &mut d.poses {
        pose.values = pose.values.iter().map(|(k, v)| (format!("{prefix}{k}"), *v)).collect();
    }
    d
}

struct Prefix<'a>(&'a str);

impl Prefix<'_> {
    /// Empty references stay empty.
    fn id(&self, s: &mut String) {
        if !s.is_empty() {
            s.insert_str(0, self.0);
        }
    }
    fn ids(&self, list: &mut [String]) {
        list.iter_mut().for_each(|s| self.id(s));
    }
    fn pairs(&self, list: &mut [(String, String)]) {
        for (a, b) in list {
            self.id(a);
            self.id(b);
        }
    }
    fn lp(&self, l: &mut LoopDef) {
        match &mut l.condition {
            Condition::DistanceLessThan { node_a, node_b, .. } => {
                self.id(node_a);
                self.id(node_b);
            }
            Condition::AllDistancesLessThan { pairs, .. } => self.pairs(pairs),
        }
        for s in &mut l.steps {
            match &mut s.operation {
                Operation::AlignNode { effector_node, target_node, pivot_node, joint_id, moving_bodies, .. } => {
                    for s in [effector_node, target_node, pivot_node, joint_id] {
                        self.id(s);
                    }
                    self.ids(moving_bodies);
                }
                Operation::CloseLoops { joints, pairs, .. } => {
                    for j in joints {
                        self.id(&mut j.joint_id);
                        self.id(&mut j.pivot_node);
                        self.ids(&mut j.moving_bodies);
                    }
                    self.pairs(pairs);
                }
            }
        }
    }
}

/// Combines several definitions into one; ids must be unique across all parts.
/// Poses of the same name are combined (each part sets its own actuators).
pub fn merge_definitions(name: &str, description: &str, parts: &[MechanismDefinition]) -> Result<MechanismDefinition, Error> {
    let mut merged = MechanismDefinition { name: name.into(), description: description.into(), ..Default::default() };
    let mut poses: IndexMap<String, IndexMap<String, f64>> = IndexMap::new();
    for p in parts {
        merged.system.bodies.extend(p.system.bodies.iter().cloned());
        merged.system.global_nodes.extend(p.system.global_nodes.iter().cloned());
        merged.system.joints.extend(p.system.joints.iter().cloned());
        merged.actuators.extend(p.actuators.iter().cloned());
        merged.sequence.extend(p.sequence.iter().cloned());
        for pose in &p.poses {
            poses.entry(pose.name.clone()).or_default().extend(pose.values.clone());
        }
    }
    merged.poses = poses.into_iter().map(|(name, values)| PoseDef { name, values }).collect();

    let mut issues = Vec::new();
    let mut duplicates = |kind: &str, list: Vec<&String>| {
        let mut seen = Vec::new();
        let mut reported = Vec::new();
        for x in list {
            if seen.contains(&x) && !reported.contains(&x) {
                issues.push(format!("duplicate {kind} id \"{x}\""));
                reported.push(x);
            }
            seen.push(x);
        }
    };
    let s = &merged.system;
    duplicates("body", s.bodies.iter().map(|b| &b.id).collect());
    duplicates("node", s.bodies.iter().flat_map(|b| b.nodes.iter().map(|n| &n.id)).chain(s.global_nodes.iter().map(|n| &n.id)).collect());
    duplicates("joint", s.joints.iter().map(|j| &j.id).collect());
    duplicates("actuator", merged.actuators.iter().map(|a| &a.id).collect());
    if issues.is_empty() {
        Ok(merged)
    } else {
        Err(Error::Definition(issues))
    }
}
