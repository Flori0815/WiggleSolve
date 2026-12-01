use indexmap::IndexMap;
use serde::Serialize;

use super::tree::{TreeSolution, TreeSolver};
use crate::mechanism::{Mechanism, SolveResult, MAX_STEP_FRACTION};

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct BodyDeviation {
    pub body: String,
    /// Largest node position difference on this body (length units).
    pub max: f64,
}

/// - `agree`: both converged to the same unique pose, apart by no more than `allowed_deviation`
/// - `differ`: both converged, pose unique, but further apart than that
/// - `not-unique`: both converged, the loops keep mobility — several poses are valid
/// - `convergence`: only one of the solvers converged
/// - `both-failed`: neither converged
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum ComparisonVerdict {
    Agree,
    Differ,
    NotUnique,
    Convergence,
    BothFailed,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TreeSummary {
    pub converged: bool,
    pub iterations: usize,
    pub residual: f64,
    pub mobility: usize,
    pub amplification: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SolverComparison {
    pub verdict: ComparisonVerdict,
    /// Largest loop tolerance of the mechanism (length units).
    pub tolerance: f64,
    /// How far two correct solutions may be apart: twice the tolerance, amplified
    /// through the linkage, at least 0.1 mm.
    pub allowed_deviation: f64,
    pub wiggle: SolveResult,
    pub tree: TreeSummary,
    /// Largest node position difference between both solutions.
    pub max_deviation: f64,
    /// Root mean square of all node position differences.
    pub rms_deviation: f64,
    /// Bodies sorted by deviation, largest first.
    pub bodies: Vec<BodyDeviation>,
    /// The reference solution, for display.
    pub solution: Solution,
}

/// Reference pose: world transform of every body (column-major) and position of every node.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Solution {
    pub bodies: IndexMap<String, [f64; 16]>,
    pub nodes: IndexMap<String, [f64; 3]>,
}

/// Runs the independent tree solver alongside a mechanism. Create it when the
/// simulation starts (reference pose) and call `update` after every drive.
#[derive(Clone, Debug)]
pub struct SolverComparator {
    solver: TreeSolver,
    tolerance: f64,
}

impl SolverComparator {
    pub fn new(m: &Mechanism) -> SolverComparator {
        let mut initial = IndexMap::new();
        for (id, j) in &m.system.joints {
            initial.insert(format!("joint:{id}"), j.value);
        }
        for a in &m.actuators {
            initial.insert(format!("act:{}", a.id), m.actuator_value(&a.id));
        }
        let def = m.to_definition();
        let tolerance = def.sequence.iter().map(|l| l.condition.threshold()).fold(0.0, f64::max);
        SolverComparator { solver: TreeSolver::new(&def, initial), tolerance }
    }

    /// Solves the reference for the mechanism's current actuator values.
    pub fn solve(&mut self, m: &Mechanism) -> TreeSolution {
        let values: Vec<(String, f64)> = m.actuators.iter().map(|a| (a.id.clone(), m.actuator_value(&a.id))).collect();
        let travel: IndexMap<String, f64> = m
            .actuators
            .iter()
            .map(|a| {
                let [lo, hi] = m.actuator_limits(&a.id);
                (a.id.clone(), hi - lo)
            })
            .collect();
        self.solver.solve(&values, &travel, MAX_STEP_FRACTION)
    }

    pub fn update(&mut self, m: &Mechanism, wiggle: SolveResult) -> SolverComparison {
        let solution = self.solve(m);
        let mut per_body: IndexMap<String, f64> = IndexMap::new();
        let (mut sum_sq, mut count, mut max) = (0.0, 0usize, 0.0f64);
        for (id, node) in &m.system.nodes {
            let Some(reference) = solution.nodes.get(id) else { continue };
            let d = node.absolute.position().distance(*reference);
            sum_sq += d * d;
            count += 1;
            max = max.max(d);
            if let Some(body) = &node.body {
                let e = per_body.entry(body.clone()).or_insert(0.0);
                *e = e.max(d);
            }
        }
        let TreeSolution { converged, iterations, residual, mobility, amplification, .. } = solution.clone();
        let allowed_deviation = f64::max(1e-4, 2.0 * self.tolerance * amplification.max(1.0));
        let verdict = if wiggle.converged != converged {
            ComparisonVerdict::Convergence
        } else if !converged {
            ComparisonVerdict::BothFailed
        } else if mobility > 0 {
            ComparisonVerdict::NotUnique
        } else if max <= allowed_deviation {
            ComparisonVerdict::Agree
        } else {
            ComparisonVerdict::Differ
        };
        let mut bodies: Vec<BodyDeviation> = per_body.into_iter().map(|(body, max)| BodyDeviation { body, max }).collect();
        bodies.sort_by(|a, b| b.max.total_cmp(&a.max));
        SolverComparison {
            verdict,
            tolerance: self.tolerance,
            allowed_deviation,
            wiggle,
            tree: TreeSummary { converged, iterations, residual, mobility, amplification },
            max_deviation: max,
            rms_deviation: if count > 0 { (sum_sq / count as f64).sqrt() } else { 0.0 },
            bodies,
            solution: Solution {
                bodies: solution.bodies.iter().map(|(k, m)| (k.clone(), m.0)).collect(),
                nodes: solution.nodes.iter().map(|(k, v)| (k.clone(), v.to_array())).collect(),
            },
        }
    }
}
