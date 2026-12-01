//! Half-built definitions (as an editor produces them) load and solve without panicking.

use wigglesolve::mechanism::Mechanism;
use wigglesolve::reference::SolverComparator;

const HALF_BUILT: &str = r#"{
  "name": "half", "description": "",
  "system": {
    "bodies": [{ "id": "b", "nodes": [{ "id": "n", "localTransform": [1,0,0,0, 0,1,0,0, 0,0,1,0, 1,0,0,1],
                 "lookAt": { "axis": "x", "target": "missing" } }] },
               { "id": "empty", "nodes": [] }],
    "globalNodes": [],
    "joints": [{ "id": "joint_1", "type": "revolute", "axis": [0, 0, 1], "limits": [-3, 3] }]
  },
  "actuators": [
    { "id": "a", "type": "revolute", "axis": "z", "pivotNode": "", "movingBodies": [] },
    { "id": "c", "type": "prismatic", "axis": "x", "pivotNode": "nowhere", "movingBodies": ["ghost", "b"] }
  ],
  "sequence": [
    { "type": "loop", "max_iterations": 100,
      "condition": { "type": "distance_less_than", "nodeA": "", "nodeB": "", "threshold": 0.01 },
      "steps": [{ "type": "operation", "operation": { "type": "align_node", "effectorNode": "", "targetNode": "",
                  "pivotNode": "", "jointId": "joint_1", "movingBodies": [] } },
                { "type": "operation", "operation": { "type": "align_node", "effectorNode": "n", "targetNode": "x",
                  "pivotNode": "n", "jointId": "nope", "movingBodies": ["b"] } }] },
    { "type": "loop", "max_iterations": 10,
      "condition": { "type": "all_distances_less_than", "pairs": [["n", "?"]], "threshold": 0.01 },
      "steps": [{ "type": "operation", "operation": { "type": "close_loops", "joints": [{ "jointId": "zz", "pivotNode": "q", "movingBodies": ["w"] }],
                  "pairs": [["n", "?"]] } }] }
  ]
}"#;

#[test]
fn half_built_definitions_never_panic() {
    let mut m = Mechanism::from_json(HALF_BUILT).unwrap();
    let r = m.solve();
    assert!(!r.converged);
    let mut cmp = SolverComparator::new(&m);
    let start = m.start_simulation();
    cmp.update(&m, start);
    for id in ["a", "c"] {
        let r = m.drive(id, 0.5).unwrap();
        cmp.update(&m, r);
    }
    m.drive_group("none", 1.0).unwrap();
    m.capture_pose(None);
    m.blend_poses("Neutral", "Pose 1", 0.5).unwrap();
    let _ = m.joint_frames();
    m.stop_simulation();
    Mechanism::from_json(&wigglesolve::format::to_pretty_json(&m.to_definition())).unwrap();
}
