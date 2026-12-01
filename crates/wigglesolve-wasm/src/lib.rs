//! WebAssembly bindings of the Rust core, wrapped for TypeScript by
//! `packages/core` (`@wigglesolve/core`). Structured data crosses the boundary
//! as JSON strings, per-frame state as `Float64Array`s in id order.

use serde::Serialize;
use serde_json::json;
use wasm_bindgen::prelude::*;
use wigglesolve::definition::parse_definition;
use wigglesolve::format::to_pretty_json;
use wigglesolve::math::Mat4;
use wigglesolve::mechanism::{Mechanism, SolveResult};
use wigglesolve::reference::SolverComparator;
use wigglesolve::visual::{mesh_from_world_triangles, Style};
use wigglesolve::Error;

/// Errors reach JavaScript as a JSON string `{"kind", "message", "issues"}`.
fn js_error(e: Error) -> JsValue {
    let (kind, issues) = match &e {
        Error::Definition(i) => ("definition", i.clone()),
        Error::Parameters(i) => ("parameters", i.clone()),
        Error::Unknown(m) => ("unknown", vec![m.clone()]),
        Error::Solve(m) => ("solve", vec![m.clone()]),
    };
    JsValue::from_str(&json!({ "kind": kind, "message": e.to_string(), "issues": issues }).to_string())
}

fn to_json<T: Serialize>(v: &T) -> String {
    serde_json::to_string(v).expect("serialisable")
}

#[wasm_bindgen]
pub struct WasmMechanism {
    m: Mechanism,
}

#[wasm_bindgen]
impl WasmMechanism {
    #[wasm_bindgen(js_name = fromJson)]
    pub fn from_json(text: &str) -> Result<WasmMechanism, JsValue> {
        Ok(WasmMechanism { m: Mechanism::from_json(text).map_err(js_error)? })
    }

    /// Definition with explicit body placements and current poses (pretty JSON).
    #[wasm_bindgen(js_name = toJson)]
    pub fn to_json(&self) -> String {
        to_pretty_json(&self.m.to_definition())
    }

    // ── Structure (fixed until the next build) ──────────────────────────────

    #[wasm_bindgen(js_name = bodyIds)]
    pub fn body_ids(&self) -> Vec<String> {
        self.m.system.bodies.keys().cloned().collect()
    }

    #[wasm_bindgen(js_name = nodeIds)]
    pub fn node_ids(&self) -> Vec<String> {
        self.m.system.nodes.keys().cloned().collect()
    }

    #[wasm_bindgen(js_name = jointIds)]
    pub fn joint_ids(&self) -> Vec<String> {
        self.m.system.joints.keys().cloned().collect()
    }

    /// `{ nodes: [{id, body, anchor, local}], joints: [{id, type, axis, limits}] }` in id order.
    #[wasm_bindgen(js_name = structureJson)]
    pub fn structure_json(&self) -> String {
        let s = &self.m.system;
        let nodes: Vec<_> =
            s.nodes.values().map(|n| json!({ "id": n.id, "body": n.body, "anchor": n.anchor, "local": n.local.0.to_vec() })).collect();
        let joints: Vec<_> = s.joints.values().map(|j| json!({ "id": j.id, "type": j.kind, "axis": j.axis, "limits": j.limits })).collect();
        json!({ "nodes": nodes, "joints": joints }).to_string()
    }

    // ── State (changes with every solve) ────────────────────────────────────

    /// 16 values per body (column-major), in `bodyIds` order.
    #[wasm_bindgen(js_name = bodyTransforms)]
    pub fn body_transforms(&self) -> Vec<f64> {
        self.m.system.bodies.values().flat_map(|b| b.transform.0).collect()
    }

    /// 16 values per node (world, column-major), in `nodeIds` order.
    #[wasm_bindgen(js_name = nodeTransforms)]
    pub fn node_transforms(&self) -> Vec<f64> {
        self.m.system.nodes.values().flat_map(|n| n.absolute.0).collect()
    }

    /// In `jointIds` order.
    #[wasm_bindgen(js_name = jointValues)]
    pub fn joint_values(&self) -> Vec<f64> {
        self.m.system.joints.values().map(|j| j.value).collect()
    }

    // ── Actuators ───────────────────────────────────────────────────────────

    #[wasm_bindgen(js_name = actuatorValue)]
    pub fn actuator_value(&self, id: &str) -> f64 {
        self.m.actuator_value(id)
    }

    /// `[lo, hi]`.
    #[wasm_bindgen(js_name = actuatorLimits)]
    pub fn actuator_limits(&self, id: &str) -> Vec<f64> {
        self.m.actuator_limits(id).to_vec()
    }

    /// `[{group, actuators}]`.
    #[wasm_bindgen(js_name = actuatorGroupsJson)]
    pub fn actuator_groups_json(&self) -> String {
        let groups: Vec<_> =
            self.m.actuator_groups().into_iter().map(|(group, actuators)| json!({ "group": group, "actuators": actuators })).collect();
        to_json(&groups)
    }

    #[wasm_bindgen(js_name = groupFraction)]
    pub fn group_fraction(&self, group: &str) -> f64 {
        self.m.group_fraction(group)
    }

    // ── Solving (results as SolveResult JSON) ───────────────────────────────

    pub fn solve(&mut self) -> String {
        to_json(&self.m.solve())
    }

    pub fn drive(&mut self, id: &str, value: f64) -> Result<String, JsValue> {
        self.m.drive(id, value).map(|r| to_json(&r)).map_err(js_error)
    }

    /// `targets`: JSON object `{id: value}`.
    #[wasm_bindgen(js_name = driveTo)]
    pub fn drive_to(&mut self, targets: &str) -> Result<String, JsValue> {
        let map: targets::Targets = serde_json::from_str(targets).map_err(|e| JsValue::from_str(&e.to_string()))?;
        self.m.drive_to(&map.0).map(|r| to_json(&r)).map_err(js_error)
    }

    #[wasm_bindgen(js_name = driveGroup)]
    pub fn drive_group(&mut self, group: &str, fraction: f64) -> Result<String, JsValue> {
        self.m.drive_group(group, fraction).map(|r| to_json(&r)).map_err(js_error)
    }

    // ── Poses ───────────────────────────────────────────────────────────────

    #[wasm_bindgen(js_name = posesJson)]
    pub fn poses_json(&self) -> String {
        to_json(&self.m.poses)
    }

    /// Returns the name of the saved pose.
    #[wasm_bindgen(js_name = capturePose)]
    pub fn capture_pose(&mut self, name: Option<String>) -> String {
        self.m.capture_pose(name.as_deref()).name
    }

    #[wasm_bindgen(js_name = renamePose)]
    pub fn rename_pose(&mut self, from: &str, to: &str) -> bool {
        self.m.rename_pose(from, to)
    }

    #[wasm_bindgen(js_name = removePose)]
    pub fn remove_pose(&mut self, name: &str) {
        self.m.remove_pose(name)
    }

    #[wasm_bindgen(js_name = blendPoses)]
    pub fn blend_poses(&mut self, from: &str, to: &str, t: f64) -> Result<String, JsValue> {
        self.m.blend_poses(from, to, t).map(|r| to_json(&r)).map_err(js_error)
    }

    // ── Simulation lifecycle ────────────────────────────────────────────────

    #[wasm_bindgen(js_name = isSimulating)]
    pub fn is_simulating(&self) -> bool {
        self.m.is_simulating()
    }

    #[wasm_bindgen(js_name = startSimulation)]
    pub fn start_simulation(&mut self) -> String {
        to_json(&self.m.start_simulation())
    }

    #[wasm_bindgen(js_name = stopSimulation)]
    pub fn stop_simulation(&mut self) {
        self.m.stop_simulation()
    }

    #[wasm_bindgen(js_name = jointFramesJson)]
    pub fn joint_frames_json(&self) -> String {
        to_json(&self.m.joint_frames())
    }
}

mod targets {
    use serde::de::{Deserializer, MapAccess, Visitor};

    /// `{id: value}` keeping the given order.
    pub struct Targets(pub Vec<(String, f64)>);

    impl<'de> serde::Deserialize<'de> for Targets {
        fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
            struct V;
            impl<'de> Visitor<'de> for V {
                type Value = Targets;
                fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                    f.write_str("an object of actuator values")
                }
                fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Targets, A::Error> {
                    let mut out = Vec::new();
                    while let Some(entry) = map.next_entry::<String, f64>()? {
                        out.push(entry);
                    }
                    Ok(Targets(out))
                }
            }
            d.deserialize_map(V)
        }
    }
}

#[wasm_bindgen]
pub struct WasmComparator {
    c: SolverComparator,
}

#[wasm_bindgen]
impl WasmComparator {
    #[wasm_bindgen(constructor)]
    pub fn new(mechanism: &WasmMechanism) -> WasmComparator {
        WasmComparator { c: SolverComparator::new(&mechanism.m) }
    }

    /// `result`: the SolveResult JSON of WiggleSolve's solve; returns the SolverComparison JSON.
    pub fn update(&mut self, mechanism: &WasmMechanism, result: &str) -> Result<String, JsValue> {
        let wiggle: SolveResult = serde_json::from_str(result).map_err(|e| JsValue::from_str(&e.to_string()))?;
        Ok(to_json(&self.c.update(&mechanism.m, wiggle)))
    }
}

/// Validation issues (`[path] message`) as a JSON array; empty when valid.
#[wasm_bindgen]
pub fn validate(text: &str) -> String {
    let issues = match parse_definition(text) {
        Ok(_) => vec![],
        Err(Error::Definition(issues)) => issues,
        Err(e) => vec![e.to_string()],
    };
    to_json(&issues)
}

/// Repository-style pretty JSON of any JSON text (numeric arrays on one line).
#[wasm_bindgen(js_name = formatJson)]
pub fn format_json(text: &str) -> Result<String, JsValue> {
    let v: serde_json::Value = serde_json::from_str(text).map_err(|e| JsValue::from_str(&e.to_string()))?;
    Ok(to_pretty_json(&v))
}

/// `{file: definition JSON}` of the demos produced by the parametric generators.
#[wasm_bindgen(js_name = generatedDemosJson)]
pub fn generated_demos_json() -> String {
    let demos: serde_json::Map<String, serde_json::Value> = wigglesolve::generators::generated_demos()
        .into_iter()
        .map(|(file, def)| (file.to_string(), serde_json::to_value(def).expect("serialisable")))
        .collect();
    serde_json::Value::Object(demos).to_string()
}

/// Mesh visual (JSON) from world-space triangle soup, in the frame of a body at `body_transform`.
#[wasm_bindgen(js_name = meshFromWorldTriangles)]
pub fn mesh_from_world_triangles_json(body_transform: &[f64], positions: &[f64], scale: f64) -> Result<String, JsValue> {
    let t = Mat4::from_slice(body_transform).ok_or_else(|| JsValue::from_str("body transform needs 16 values"))?;
    Ok(to_json(&mesh_from_world_triangles(&t, positions, scale, Style::default())))
}

#[wasm_bindgen]
pub fn version() -> String {
    env!("CARGO_PKG_VERSION").into()
}
