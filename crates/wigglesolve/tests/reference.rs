//! Reference (tree) solver and the comparison against WiggleSolve.

use std::path::Path;

use indexmap::IndexMap;
use wigglesolve::definition::{parse_definition, ActuatorDef, MechanismDefinition, OutputDef};
use wigglesolve::generators::geometry::DEG;
use wigglesolve::generators::{dropped_hinge_flap, widebody_wing, DroppedHingeFlapParams, WidebodyWingParams};
use wigglesolve::math::{Axis, Mat4};
use wigglesolve::mechanism::{Mechanism, SolveResult};
use wigglesolve::model::JointType;
use wigglesolve::reference::{ComparisonVerdict, SolverComparator, TreeSolver};

fn demo(file: &str) -> MechanismDefinition {
    parse_definition(&std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../demos").join(file)).unwrap()).unwrap()
}

fn converged() -> SolveResult {
    SolveResult { converged: true, ..Default::default() }
}

#[test]
fn agrees_on_the_flap_with_independent_drives() {
    let mut m = Mechanism::from_definition(&dropped_hinge_flap(&DroppedHingeFlapParams::default()).unwrap());
    let mut cmp = SolverComparator::new(&m);
    let start = m.start_simulation();
    assert_eq!(cmp.update(&m, start).verdict, ComparisonVerdict::Agree);
    for (a, b) in [(30.0, 30.0), (60.0, 20.0), (10.0, 45.0)] {
        m.drive("gra_1", a * DEG).unwrap();
        let w = m.drive("gra_2", b * DEG).unwrap();
        let r = cmp.update(&m, w);
        assert_eq!(r.verdict, ComparisonVerdict::Agree);
        assert_eq!(r.tree.mobility, 0);
        assert!(r.max_deviation < 1e-4);
        assert_eq!(r.bodies[0].max, r.max_deviation);
    }
}

#[test]
fn allows_the_deviation_amplified_through_the_linkage() {
    let mut m = Mechanism::from_definition(&demo("periscope.json"));
    let w = m.start_simulation();
    let mut cmp = SolverComparator::new(&m);
    cmp.update(&m, w);
    let w = m.drive("raise_joint", 1.25).unwrap();
    let r = cmp.update(&m, w);
    assert!(r.tree.amplification > 1.0);
    assert!((r.allowed_deviation - 2.0 * r.tolerance * r.tree.amplification).abs() < 1e-10);
    assert_eq!(r.verdict, ComparisonVerdict::Agree);
}

#[test]
fn agrees_on_the_complete_wing() {
    let mut m = Mechanism::from_definition(&widebody_wing(&WidebodyWingParams::default()).unwrap());
    let mut cmp = SolverComparator::new(&m);
    let start = m.start_simulation();
    cmp.update(&m, start);
    for g in ["Flaps", "Spoilers", "Aileron"] {
        let w = m.drive_group(g, 0.7).unwrap();
        let r = cmp.update(&m, w);
        assert_eq!(r.verdict, ComparisonVerdict::Agree, "{g}");
        assert!(r.rms_deviation < 1e-4, "{g}: {}", r.rms_deviation);
    }
}

#[test]
fn verdicts_for_redundant_failing_and_moved_mechanisms() {
    let mut arm = Mechanism::from_definition(&demo("three_link_arm.json"));
    let mut cmp = SolverComparator::new(&arm);
    let start = arm.start_simulation();
    cmp.update(&arm, start);
    let w = arm.drive("j1", 1.0).unwrap();
    let r = cmp.update(&arm, w);
    assert_eq!((r.verdict, r.tree.mobility), (ComparisonVerdict::NotUnique, 1));

    let mut crane = Mechanism::from_definition(&demo("hydraulic_crane.json"));
    let mut cmp = SolverComparator::new(&crane);
    let start = crane.start_simulation();
    assert_eq!(cmp.update(&crane, start).verdict, ComparisonVerdict::BothFailed);
    assert_eq!(cmp.update(&crane, converged()).verdict, ComparisonVerdict::Convergence);

    let mut flap = Mechanism::from_definition(&dropped_hinge_flap(&DroppedHingeFlapParams::default()).unwrap());
    let mut cmp = SolverComparator::new(&flap);
    flap.start_simulation();
    let body = flap.system.bodies.get_mut("flap_1").unwrap();
    body.transform = Mat4::translation(0.0, 0.1, 0.0).mul(&body.transform);
    flap.system.update_all();
    assert_eq!(cmp.update(&flap, converged()).verdict, ComparisonVerdict::Differ);

    let empty = Mechanism::from_definition(&MechanismDefinition::default());
    let r = SolverComparator::new(&empty).update(&empty, converged());
    assert_eq!((r.verdict, r.rms_deviation, r.bodies.len()), (ComparisonVerdict::Agree, 0.0, 0));
}

#[test]
fn actuator_outputs_and_repeated_joint_uses() {
    let mut def = demo("three_link_arm.json");
    def.sequence.clear();
    let bodies = |b: &[&str]| b.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    def.actuators = vec![ActuatorDef {
        id: "shaft".into(),
        kind: JointType::Revolute,
        axis: Axis::Z,
        pivot_node: "base_pivot".into(),
        moving_bodies: bodies(&["link1_body", "link2_body", "link3_body"]),
        group: None,
        outputs: vec![
            OutputDef { pivot_node: "link2_end".into(), moving_bodies: bodies(&["link3_body"]), ratio: Some(2.0) },
            OutputDef { pivot_node: "link2_end".into(), moving_bodies: bodies(&["link3_body"]), ratio: None },
        ],
    }];
    let r = TreeSolver::new(&def, IndexMap::new()).solve(&[("shaft".into(), 0.1)], &IndexMap::new(), 0.05);
    let mut m = Mechanism::from_definition(&def);
    m.set_actuator_value("shaft", 0.1).unwrap();
    let ours = m.system.position("link3_end").unwrap();
    assert!(r.nodes["link3_end"].distance(ours) < 1e-9);

    let mut twice = demo("three_link_arm.json");
    let step = twice.sequence[0].steps[0].clone();
    twice.sequence[0].steps.push(step);
    assert!(TreeSolver::new(&twice, IndexMap::new()).solve(&[], &IndexMap::new(), 0.05).converged);
}

#[test]
fn mechanisms_without_loops_place_directly_from_the_drives() {
    let mut def = demo("three_link_arm.json");
    def.sequence.clear();
    let r = TreeSolver::new(&def, IndexMap::new()).solve(&[("j1".into(), std::f64::consts::FRAC_PI_2)], &IndexMap::new(), 0.05);
    assert!(r.converged);
    assert!((r.nodes["link1_end"].y - 1.5).abs() < 1e-9);
}
