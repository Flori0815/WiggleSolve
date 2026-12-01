//! Golden parity with the former TypeScript core: every demo is driven through
//! a fixed scenario and compared to `tests/fixtures/parity.json`, frozen from
//! that core before it was replaced (both solvers: convergence, mobility and
//! every node position).

use std::path::Path;

use serde_json::Value;
use wigglesolve::mechanism::{Mechanism, SolveResult};
use wigglesolve::reference::SolverComparator;

struct Step {
    label: String,
    actuators: Vec<(String, f64)>,
    wiggle_converged: bool,
    wiggle: Vec<(String, [f64; 3])>,
    tree_converged: bool,
    mobility: usize,
    tree: Vec<(String, [f64; 3])>,
}

fn run(m: &mut Mechanism) -> Vec<Step> {
    let mut cmp = SolverComparator::new(m);
    let mut steps = Vec::new();
    let mut record = |m: &Mechanism, cmp: &mut SolverComparator, label: String, wiggle: SolveResult| {
        let c = cmp.update(m, wiggle.clone());
        steps.push(Step {
            label,
            actuators: m.actuators.iter().map(|a| (a.id.clone(), m.actuator_value(&a.id))).collect(),
            wiggle_converged: wiggle.converged,
            wiggle: m.system.nodes.iter().map(|(id, n)| (id.clone(), n.absolute.position().to_array())).collect(),
            tree_converged: c.tree.converged,
            mobility: c.tree.mobility,
            tree: c.solution.nodes.into_iter().collect(),
        });
    };
    let start = m.start_simulation();
    record(m, &mut cmp, "start".into(), start);
    let groups = m.actuator_groups();
    if !groups.is_empty() {
        for (group, _) in groups {
            let r = m.drive_group(&group, 0.6).unwrap();
            record(m, &mut cmp, format!("group {group} 0.6"), r);
        }
    } else {
        let ids: Vec<String> = m.actuators.iter().take(3).map(|a| a.id.clone()).collect();
        for id in ids {
            let [lo, hi] = m.actuator_limits(&id);
            let r = m.drive(&id, lo + 0.6 * (hi - lo)).unwrap();
            record(m, &mut cmp, format!("{id} 0.6"), r);
        }
    }
    steps
}

fn deviation(actual: &[(String, [f64; 3])], expected: &Value) -> (f64, String) {
    let mut worst = (0.0, String::new());
    for (id, p) in actual {
        let e = &expected[id];
        assert!(e.is_array(), "node {id} missing in fixture");
        let d = (0..3).map(|i| (p[i] - e[i].as_f64().unwrap()).powi(2)).sum::<f64>().sqrt();
        if d > worst.0 {
            worst = (d, id.clone());
        }
    }
    worst
}

#[test]
fn matches_typescript_core() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let fixtures: Value =
        serde_json::from_str(&std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/parity.json")).unwrap())
            .unwrap();
    let mut failures = Vec::new();
    for (key, expected) in fixtures.as_object().unwrap() {
        let json = std::fs::read_to_string(root.join(key)).unwrap();
        let mut m = Mechanism::from_json(&json).unwrap_or_else(|e| panic!("{key}: {e}"));
        let tolerance = expected["tolerance"].as_f64().unwrap();
        // Single vs double precision and iterative solving: positions agree to the loop tolerance.
        let allowed = f64::max(1e-4, 2.0 * tolerance);
        let steps = run(&mut m);
        let exp_steps = expected["steps"].as_array().unwrap();
        assert_eq!(steps.len(), exp_steps.len(), "{key}: step count");
        for (s, e) in steps.iter().zip(exp_steps) {
            assert_eq!(s.label, e["label"].as_str().unwrap(), "{key}");
            for (id, v) in &s.actuators {
                let ev = e["actuators"][id].as_f64().unwrap();
                if (v - ev).abs() > 1e-6 {
                    failures.push(format!("{key} [{}] actuator {id}: {v} vs {ev}", s.label));
                }
            }
            let (dw, nw) = deviation(&s.wiggle, &e["wiggle"]["nodes"]);
            let (dt, nt) = deviation(&s.tree, &e["tree"]["nodes"]);
            let ew = e["wiggle"]["converged"].as_bool().unwrap();
            let et = e["tree"]["converged"].as_bool().unwrap();
            let em = e["tree"]["mobility"].as_u64().unwrap() as usize;
            println!(
                "{key:45} {:28} wiggle {:>5}/{:<5} {dw:.2e} ({nw})  tree {:>5}/{:<5} mob {}/{} {dt:.2e} ({nt})",
                s.label, s.wiggle_converged, ew, s.tree_converged, et, s.mobility, em
            );
            if s.wiggle_converged != ew {
                failures.push(format!("{key} [{}] wiggle converged {} vs {ew}", s.label, s.wiggle_converged));
            }
            if s.tree_converged != et || s.mobility != em {
                failures.push(format!("{key} [{}] tree converged/mobility {}/{} vs {et}/{em}", s.label, s.tree_converged, s.mobility));
            }
            if ew && dw > allowed {
                failures.push(format!("{key} [{}] wiggle node {nw} off by {dw:.2e}", s.label));
            }
            if et && dt > allowed {
                failures.push(format!("{key} [{}] tree node {nt} off by {dt:.2e}", s.label));
            }
        }
    }
    assert!(failures.is_empty(), "{} parity failures:\n{}", failures.len(), failures.join("\n"));
}
