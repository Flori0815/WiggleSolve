//! Parametric generators that emit definitions for families of mechanisms
//! (see `docs/high-lift-systems.md`), and the demo files generated from them.

pub mod dropped_hinge_flap;
pub mod geometry;
pub mod hinged_surface;
pub mod widebody_wing;

use crate::definition::{
    BodyDef, Condition, JointDef, LoopDef, LoopKind, MechanismDefinition, MeshVisual, NodeDef, Operation, StepDef, StepKind,
};
use crate::model::JointType;

pub use dropped_hinge_flap::{dropped_hinge_flap, DroppedHingeFlapParams, Spanwise, SupportSpec};
pub use hinged_surface::{hinged_surface, Drive, HingedSurfaceParams, Tracks};
pub use widebody_wing::{widebody_wing, WidebodyWingParams};

/// Demo files in `demos/` that are generated from a parametric mechanism.
pub fn generated_demos() -> Vec<(&'static str, MechanismDefinition)> {
    vec![
        ("dropped_hinge_flap.json", dropped_hinge_flap(&DroppedHingeFlapParams::default()).expect("default flap is valid")),
        ("widebody_wing.json", widebody_wing(&WidebodyWingParams::default()).expect("default wing is valid")),
    ]
}

fn body(id: &str, nodes: Vec<NodeDef>, visuals: Vec<MeshVisual>) -> BodyDef {
    BodyDef { id: id.into(), transform: Some(geometry::identity16()), nodes, visuals }
}

fn revolute(id: &str, axis: [f64; 3], limits: [f64; 2]) -> JointDef {
    JointDef { id: id.into(), kind: JointType::Revolute, axis, limits }
}

fn pair(a: &str, b: &str) -> (String, String) {
    (a.into(), b.into())
}

/// One loop of at most 50 iterations around one operation.
fn single_loop(condition: Condition, operation: Operation) -> LoopDef {
    LoopDef { kind: LoopKind::Loop, max_iterations: 50, condition, steps: vec![StepDef { kind: StepKind::Operation, operation }] }
}
