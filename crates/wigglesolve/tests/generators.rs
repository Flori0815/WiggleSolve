//! Parametric generators: flap, hinged surfaces, wing, composition.

use std::path::Path;

use wigglesolve::compose::{merge_definitions, prefix_definition};
use wigglesolve::definition::{parse_definition, MechanismDefinition, PoseDef};
use wigglesolve::format::to_pretty_json;
use wigglesolve::generators::dropped_hinge_flap::{FLAP_SPLIT_JOINT, FLAP_SPLIT_NODE};
use wigglesolve::generators::geometry::DEG;
use wigglesolve::generators::hinged_surface::ids;
use wigglesolve::generators::*;
use wigglesolve::mechanism::Mechanism;
use wigglesolve::Error;

fn mechanism(def: &MechanismDefinition) -> Mechanism {
    // Through JSON, as every consumer loads it.
    Mechanism::from_json(&to_pretty_json(def)).expect("generated definition is valid")
}

fn joint(m: &Mechanism, id: &str) -> f64 {
    m.system.joints[id].value
}

fn gap(m: &Mechanism, a: &str, b: &str) -> f64 {
    m.system.position(a).unwrap().distance(m.system.position(b).unwrap())
}

fn message(e: Error) -> String {
    e.to_string()
}

#[test]
fn generated_demos_are_up_to_date() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../demos");
    for (file, def) in generated_demos() {
        let on_disk = std::fs::read_to_string(dir.join(file)).unwrap();
        assert!(on_disk == to_pretty_json(&def), "demos/{file} is stale: cargo run -p wigglesolve --bin generate-demos");
    }
}

#[test]
fn flap_independent_drives_split_takes_the_difference() {
    let p = DroppedHingeFlapParams::default();
    let mut m = mechanism(&dropped_hinge_flap(&p).unwrap());
    assert!(m.start_simulation().converged);
    for a in (0..=60).step_by(5) {
        assert!(m.drive("gra_1", a as f64 * DEG).unwrap().converged, "gra_1 {a}°");
    }
    assert!(joint(&m, FLAP_SPLIT_JOINT) > 40.0 * DEG);
    for (a, b) in [("strut_1_end", "flap_1_lug"), ("strut_2_end", "flap_2_lug"), ("lever_2_end", "hinge_2")] {
        assert!(gap(&m, a, b) < p.tolerance);
    }
    for b in (10..=60).step_by(10) {
        assert!(m.drive("gra_2", b as f64 * DEG).unwrap().converged);
    }
    assert!(joint(&m, FLAP_SPLIT_JOINT).abs() < 0.01 * DEG);
}

#[test]
fn flap_beyond_split_range_jams_at_the_split() {
    let p = DroppedHingeFlapParams { split_range: [-10.0 * DEG, 10.0 * DEG], ..Default::default() };
    let mut m = mechanism(&dropped_hinge_flap(&p).unwrap());
    m.start_simulation();
    let r = m.drive("gra_1", 20.0 * DEG).unwrap();
    assert!(!r.converged);
    assert_eq!(r.joints_at_limit, vec![FLAP_SPLIT_JOINT.to_string()]);
}

#[test]
fn flap_split_axis_lies_in_the_section() {
    let def = dropped_hinge_flap(&DroppedHingeFlapParams::default()).unwrap();
    let flap = def.system.bodies.iter().find(|b| b.id == "flap_1").unwrap();
    let split = flap.nodes.iter().find(|n| n.id == FLAP_SPLIT_NODE).unwrap();
    // z axis of the split frame is the hinge line direction (sweep 25°).
    let z = &split.local_transform[8..11];
    assert!((z[0] - (25.0 * DEG).sin()).abs() < 1e-9 && (z[2] - (25.0 * DEG).cos()).abs() < 1e-9);
}

#[test]
fn either_support_can_be_spanwise_free() {
    let p = DroppedHingeFlapParams {
        supports: [SupportSpec { station: 0.75, spanwise: Spanwise::Free }, SupportSpec { station: 2.25, spanwise: Spanwise::Fixed }],
        ..Default::default()
    };
    let mut m = mechanism(&dropped_hinge_flap(&p).unwrap());
    assert!(m.system.bodies.contains_key("lever_1"));
    assert!(m.system.joints.contains_key("hinge_2_z"));
    m.start_simulation();
    assert!(m.drive_to(&[("gra_1".into(), 35.0 * DEG), ("gra_2".into(), 20.0 * DEG)]).unwrap().converged);
}

#[test]
fn flap_rejects_inconsistent_parameters() {
    let d = DroppedHingeFlapParams::default;
    let fixed = |station| SupportSpec { station, spanwise: Spanwise::Fixed };
    let free = |station| SupportSpec { station, spanwise: Spanwise::Free };
    let cases = [
        (DroppedHingeFlapParams { split_station: 5.0, ..d() }, "splitStation"),
        (DroppedHingeFlapParams { supports: [fixed(2.0), free(2.25)], ..d() }, "support 1"),
        (DroppedHingeFlapParams { supports: [fixed(0.75), free(1.0)], ..d() }, "support 2"),
        (DroppedHingeFlapParams { supports: [fixed(0.75), fixed(2.25)], ..d() }, "exactly one"),
        (DroppedHingeFlapParams { crank_length: 0.0, ..d() }, "crankLength"),
        (DroppedHingeFlapParams { taper: 0.0, ..d() }, "taper"),
        (DroppedHingeFlapParams { split_chord_fraction: 1.0, ..d() }, "splitChordFraction"),
    ];
    for (p, expected) in cases {
        let e = message(dropped_hinge_flap(&p).unwrap_err());
        assert!(e.contains(expected), "{e}");
    }
}

fn spoiler(range: [f64; 2], tip: [f64; 3]) -> HingedSurfaceParams {
    HingedSurfaceParams {
        actuator_group: Some("Spoilers".into()),
        ..HingedSurfaceParams::new(
            [5.0, 0.3, 4.0],
            tip,
            1.4,
            1.2,
            vec![[0.0, 0.0], [0.05, -0.08], [1.0, -0.07], [1.0, -0.04]],
            Drive::Linear { mount: [-0.25, -0.35], lug: [0.12, -0.06], station: 0.5 },
            range,
        )
    }
}

#[test]
fn linear_drive_full_stroke_gives_maximum_deflection() {
    let mut m = mechanism(&hinged_surface(&spoiler([0.0, 60.0 * DEG], [6.0, 0.3, 6.5])).unwrap());
    m.start_simulation();
    assert!(m.drive_group("Spoilers", 1.0).unwrap().converged);
    assert!((joint(&m, ids::HINGE_JOINT) - 60.0 * DEG).abs() < 0.01);
    assert!(m.drive_group("Spoilers", 0.0).unwrap().converged);
    assert!(joint(&m, ids::HINGE_JOINT).abs() < 0.01);
}

#[test]
fn hinged_surface_rejects_zero_hinge_and_toggle() {
    assert!(message(hinged_surface(&spoiler([0.0, 1.0], [5.0, 0.3, 4.0])).unwrap_err()).contains("zero length"));
    assert!(message(hinged_surface(&spoiler([-120.0 * DEG, 60.0 * DEG], [6.0, 0.3, 6.5])).unwrap_err()).contains("toggle"));
}

#[test]
fn rotary_deploy_down_moves_the_surface_down() {
    let p = HingedSurfaceParams {
        deploy_down: true,
        ..HingedSurfaceParams::new(
            [1.0, 0.0, 4.0],
            [3.0, 0.0, 9.0],
            1.0,
            0.8,
            vec![[0.0, 0.0], [0.5, 0.0], [0.5, -0.02], [0.0, -0.02]],
            Drive::Rotary { fittings: vec![], tracks: None },
            [0.0, 90.0 * DEG],
        )
    };
    let mut m = mechanism(&hinged_surface(&p).unwrap());
    assert!(m.sequence.is_empty());
    let v = &m.system.bodies[ids::SURFACE].visuals[0].vertices[3..6].to_vec();
    m.start_simulation();
    m.drive(ids::ACTUATOR, 90.0 * DEG).unwrap();
    let t = m.system.bodies[ids::SURFACE].transform;
    let moved = t.transform_point(wigglesolve::math::Vec3::new(v[0], v[1], v[2]));
    assert!(moved.y < v[1] - 0.3);
}

#[test]
fn wing_has_every_surface_and_deploys_every_group() {
    let def = widebody_wing(&WidebodyWingParams::default()).unwrap();
    let mut groups = indexmap::IndexMap::<String, usize>::new();
    for a in &def.actuators {
        *groups.entry(a.group.clone().unwrap()).or_default() += 1;
    }
    let expected: Vec<(String, usize)> = [("Leading edge", 7), ("Flaps", 4), ("Flaperon", 1), ("Aileron", 1), ("Spoilers", 7)]
        .iter()
        .map(|(g, n)| (g.to_string(), *n))
        .collect();
    assert_eq!(groups.into_iter().collect::<Vec<_>>(), expected);
    let mut m = mechanism(&def);
    assert!(m.start_simulation().converged);
    for (group, _) in m.actuator_groups() {
        for f in [0.5, 1.0, 0.0] {
            assert!(m.drive_group(&group, f).unwrap().converged, "{group} {f}");
        }
    }
    m.drive_group("Flaps", 1.0).unwrap();
    assert!(joint(&m, "ibflap_flap_split_rot").abs() < 0.05 * DEG);
    assert!(gap(&m, "obflap_lever_2_end", "obflap_hinge_2") < 1e-4);
    let narrow = widebody_wing(&WidebodyWingParams { root_chord: 9.0, ..Default::default() }).unwrap();
    assert_eq!(narrow.system.bodies.len(), def.system.bodies.len());
}

#[test]
fn prefix_and_merge() {
    let json = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../demos/three_link_arm.json")).unwrap();
    let mut def = parse_definition(&json).unwrap();
    def.poses = vec![PoseDef { name: "Up".into(), values: [("j1".to_string(), 1.0)].into_iter().collect() }];
    let a = prefix_definition(&def, "a_");
    assert!(a.system.bodies.iter().all(|b| b.id.starts_with("a_") && b.nodes.iter().all(|n| n.id.starts_with("a_"))));
    assert!(a.actuators.iter().all(|x| x.id.starts_with("a_") && x.pivot_node.starts_with("a_")));
    assert_eq!(a.poses[0].values.keys().collect::<Vec<_>>(), vec!["a_j1"]);
    let b = prefix_definition(&def, "b_");
    let merged = merge_definitions("both", "", &[a.clone(), b]).unwrap();
    assert_eq!(merged.system.bodies.len(), 2 * def.system.bodies.len());
    assert_eq!(merged.poses.len(), 1);
    assert_eq!(merged.poses[0].values.len(), 2);
    assert!(Mechanism::from_definition(&merged).start_simulation().converged);
    let e = message(merge_definitions("twice", "", &[a.clone(), a]).unwrap_err());
    assert!(e.contains("duplicate body id \"a_link1_body\""), "{e}");
}
