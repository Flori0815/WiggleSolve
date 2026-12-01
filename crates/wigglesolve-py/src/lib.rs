//! Python bindings: `wigglesolve.Mechanism`, `SolverComparator`, `validate`,
//! `generated_demos`. All kinematics live in the `wigglesolve` crate.

use indexmap::IndexMap;
use pyo3::create_exception;
use pyo3::exceptions::{PyKeyError, PyOSError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use serde_json::Value;
use wigglesolve::definition::parse_definition;
use wigglesolve::format::to_pretty_json;
use wigglesolve::mechanism::{Mechanism, SolveResult};
use wigglesolve::reference::SolverComparator;
use wigglesolve::Error;

create_exception!(wigglesolve, DefinitionError, PyValueError, "The mechanism definition (or generator parameters) is invalid.");

fn py_err(e: Error) -> PyErr {
    match e {
        Error::Unknown(m) => PyKeyError::new_err(m),
        e @ (Error::Definition(_) | Error::Parameters(_)) => DefinitionError::new_err(e.to_string()),
        e => PyValueError::new_err(e.to_string()),
    }
}

fn unknown(kind: &str, id: &str) -> PyErr {
    PyKeyError::new_err(format!("Unknown {kind} \"{id}\""))
}

/// serde value → Python object (dict keeps key order).
fn to_py(py: Python<'_>, v: &Value) -> PyResult<Py<PyAny>> {
    Ok(match v {
        Value::Null => py.None(),
        Value::Bool(b) => b.into_pyobject(py)?.to_owned().into_any().unbind(),
        Value::Number(n) => match n.as_i64() {
            Some(i) => i.into_pyobject(py)?.into_any().unbind(),
            None => n.as_f64().unwrap_or(f64::NAN).into_pyobject(py)?.into_any().unbind(),
        },
        Value::String(s) => s.into_pyobject(py)?.into_any().unbind(),
        Value::Array(items) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(to_py(py, item)?)?;
            }
            list.into_any().unbind()
        }
        Value::Object(map) => {
            let dict = PyDict::new(py);
            for (k, item) in map {
                dict.set_item(k, to_py(py, item)?)?;
            }
            dict.into_any().unbind()
        }
    })
}

/// Outcome of running the solving sequence. Truthy when converged.
#[pyclass(name = "SolveResult", module = "wigglesolve", frozen, get_all)]
#[derive(Clone)]
struct PySolveResult {
    converged: bool,
    /// Set when the sequence could not run (e.g. it references a missing node).
    error: Option<String>,
    /// When not converged: solver joints that ended at one of their limits.
    joints_at_limit: Vec<String>,
}

impl From<&SolveResult> for PySolveResult {
    fn from(r: &SolveResult) -> Self {
        PySolveResult { converged: r.converged, error: r.error.clone(), joints_at_limit: r.joints_at_limit.clone() }
    }
}

impl PySolveResult {
    fn inner(&self) -> SolveResult {
        SolveResult { converged: self.converged, error: self.error.clone(), joints_at_limit: self.joints_at_limit.clone() }
    }
}

#[pymethods]
impl PySolveResult {
    fn __bool__(&self) -> bool {
        self.converged
    }
    fn __repr__(&self) -> String {
        format!(
            "SolveResult(converged={}, error={:?}, joints_at_limit={:?})",
            if self.converged { "True" } else { "False" },
            self.error,
            self.joints_at_limit
        )
    }
}

/// A runnable mechanism: system, actuators, solving sequence and poses.
///
/// Lifecycle: load a definition, `start_simulation()` freezes its pose,
/// `drive()` actuators, `stop_simulation()` returns to the definition pose.
#[pyclass(name = "Mechanism", module = "wigglesolve")]
struct PyMechanism {
    m: Mechanism,
}

impl PyMechanism {
    fn check_actuator(&self, id: &str) -> PyResult<()> {
        self.m.actuator(id).map(|_| ()).ok_or_else(|| unknown("actuator", id))
    }
}

#[pymethods]
impl PyMechanism {
    /// Validates and builds a mechanism from definition JSON.
    #[staticmethod]
    fn from_json(text: &str) -> PyResult<Self> {
        Ok(PyMechanism { m: Mechanism::from_json(text).map_err(py_err)? })
    }

    /// Loads a definition file.
    #[staticmethod]
    fn load(path: std::path::PathBuf) -> PyResult<Self> {
        let text = std::fs::read_to_string(&path).map_err(|e| PyOSError::new_err(format!("{}: {e}", path.display())))?;
        Self::from_json(&text)
    }

    /// The definition as JSON (explicit body placements, current poses).
    fn to_json(&self) -> String {
        to_pretty_json(&self.m.to_definition())
    }

    #[getter]
    fn name(&self) -> String {
        self.m.name.clone()
    }

    #[getter]
    fn description(&self) -> String {
        self.m.description.clone()
    }

    // ── Actuators ───────────────────────────────────────────────────────────

    fn actuator_ids(&self) -> Vec<String> {
        self.m.actuators.iter().map(|a| a.id.clone()).collect()
    }

    /// Drive range (lo, hi): the limits of the joint with the actuator's id, else a default range.
    fn actuator_limits(&self, id: &str) -> PyResult<(f64, f64)> {
        self.check_actuator(id)?;
        let [lo, hi] = self.m.actuator_limits(id);
        Ok((lo, hi))
    }

    fn actuator_value(&self, id: &str) -> PyResult<f64> {
        self.check_actuator(id)?;
        Ok(self.m.actuator_value(id))
    }

    /// Moves an actuator without solving; returns the value after clamping.
    fn set_actuator_value(&mut self, id: &str, value: f64) -> PyResult<f64> {
        self.m.set_actuator_value(id, value).map_err(py_err)
    }

    /// Group name → actuator ids.
    fn actuator_groups(&self) -> IndexMap<String, Vec<String>> {
        self.m.actuator_groups().into_iter().collect()
    }

    // ── Solving ─────────────────────────────────────────────────────────────

    /// Runs the solving sequence. Never raises: failures are reported in the result.
    fn solve(&mut self) -> PySolveResult {
        (&self.m.solve()).into()
    }

    /// Drives one actuator (stepwise for large moves) and solves.
    fn drive(&mut self, id: &str, value: f64) -> PyResult<PySolveResult> {
        Ok((&self.m.drive(id, value).map_err(py_err)?).into())
    }

    /// Drives several actuators together: {id: value}.
    fn drive_to(&mut self, targets: IndexMap<String, f64>) -> PyResult<PySolveResult> {
        let targets: Vec<(String, f64)> = targets.into_iter().collect();
        Ok((&self.m.drive_to(&targets).map_err(py_err)?).into())
    }

    /// Drives every actuator of a group to `fraction` (0–1) of its range.
    fn drive_group(&mut self, group: &str, fraction: f64) -> PyResult<PySolveResult> {
        Ok((&self.m.drive_group(group, fraction).map_err(py_err)?).into())
    }

    fn group_fraction(&self, group: &str) -> f64 {
        self.m.group_fraction(group)
    }

    // ── Poses ───────────────────────────────────────────────────────────────

    fn pose_names(&self) -> Vec<String> {
        self.m.poses.iter().map(|p| p.name.clone()).collect()
    }

    /// Actuator values of a pose; unlisted actuators (and the "Neutral" pose) are 0.
    fn pose_values(&self, name: &str) -> IndexMap<String, f64> {
        self.m.pose_values(name).into_iter().collect()
    }

    /// Saves the current actuator values as a pose; returns its name.
    #[pyo3(signature = (name = None))]
    fn capture_pose(&mut self, name: Option<&str>) -> String {
        self.m.capture_pose(name).name
    }

    fn rename_pose(&mut self, old: &str, new: &str) -> bool {
        self.m.rename_pose(old, new)
    }

    fn remove_pose(&mut self, name: &str) {
        self.m.remove_pose(name)
    }

    /// Drives all actuators to `a + t·(b − a)` between two poses and solves.
    fn blend_poses(&mut self, a: &str, b: &str, t: f64) -> PyResult<PySolveResult> {
        Ok((&self.m.blend_poses(a, b, t).map_err(py_err)?).into())
    }

    // ── Simulation lifecycle ────────────────────────────────────────────────

    #[getter]
    fn is_simulating(&self) -> bool {
        self.m.is_simulating()
    }

    fn start_simulation(&mut self) -> PySolveResult {
        (&self.m.start_simulation()).into()
    }

    fn stop_simulation(&mut self) {
        self.m.stop_simulation()
    }

    // ── State ───────────────────────────────────────────────────────────────

    fn joint_ids(&self) -> Vec<String> {
        self.m.system.joints.keys().cloned().collect()
    }

    fn joint_value(&self, id: &str) -> PyResult<f64> {
        self.m.system.joints.get(id).map(|j| j.value).ok_or_else(|| unknown("joint", id))
    }

    fn joint_limits(&self, id: &str) -> PyResult<(f64, f64)> {
        self.m.system.joints.get(id).map(|j| (j.limits[0], j.limits[1])).ok_or_else(|| unknown("joint", id))
    }

    fn joint_values(&self) -> IndexMap<String, f64> {
        self.m.system.joints.iter().map(|(id, j)| (id.clone(), j.value)).collect()
    }

    fn node_ids(&self) -> Vec<String> {
        self.m.system.nodes.keys().cloned().collect()
    }

    /// World position (x, y, z) of a node.
    fn node_position(&self, id: &str) -> PyResult<(f64, f64, f64)> {
        let p = self.m.system.position(id).ok_or_else(|| unknown("node", id))?;
        Ok((p.x, p.y, p.z))
    }

    fn node_positions(&self) -> IndexMap<String, (f64, f64, f64)> {
        self.m
            .system
            .nodes
            .iter()
            .map(|(id, n)| {
                let p = n.absolute.position();
                (id.clone(), (p.x, p.y, p.z))
            })
            .collect()
    }

    /// World transform of a node: 16 values, column-major.
    fn node_transform(&self, id: &str) -> PyResult<Vec<f64>> {
        self.m.system.nodes.get(id).map(|n| n.absolute.0.to_vec()).ok_or_else(|| unknown("node", id))
    }

    fn body_ids(&self) -> Vec<String> {
        self.m.system.bodies.keys().cloned().collect()
    }

    /// World transform of a body: 16 values, column-major.
    fn body_transform(&self, id: &str) -> PyResult<Vec<f64>> {
        self.m.system.bodies.get(id).map(|b| b.transform.0.to_vec()).ok_or_else(|| unknown("body", id))
    }

    /// Every joint with its pivot node, axis and role ("actuator" or "solver").
    fn joint_frames(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        to_py(py, &serde_json::to_value(self.m.joint_frames()).expect("serialisable"))
    }

    fn __repr__(&self) -> String {
        format!(
            "Mechanism(name={:?}, bodies={}, joints={}, actuators={})",
            self.m.name,
            self.m.system.bodies.len(),
            self.m.system.joints.len(),
            self.m.actuators.len()
        )
    }
}

/// Independent reference solver run alongside a mechanism. Create it when the
/// simulation starts and call `update()` after every drive.
#[pyclass(name = "SolverComparator", module = "wigglesolve")]
struct PySolverComparator {
    c: SolverComparator,
}

#[pymethods]
impl PySolverComparator {
    #[new]
    fn new(mechanism: PyRef<'_, PyMechanism>) -> Self {
        PySolverComparator { c: SolverComparator::new(&mechanism.m) }
    }

    /// Solves the reference and compares it with the mechanism's current pose.
    /// Returns a dict: verdict, tolerance, allowedDeviation, wiggle, tree,
    /// maxDeviation, rmsDeviation, bodies, solution {bodies, nodes}.
    fn update(&mut self, py: Python<'_>, mechanism: PyRef<'_, PyMechanism>, result: PyRef<'_, PySolveResult>) -> PyResult<Py<PyAny>> {
        let c = self.c.update(&mechanism.m, result.inner());
        to_py(py, &serde_json::to_value(c).expect("serialisable"))
    }
}

/// Validation issues of a definition (`[path] message`); empty when valid.
#[pyfunction]
fn validate(text: &str) -> Vec<String> {
    match parse_definition(text) {
        Ok(_) => vec![],
        Err(Error::Definition(issues)) => issues,
        Err(e) => vec![e.to_string()],
    }
}

/// Demo files generated by the parametric generators: file name → JSON.
#[pyfunction]
fn generated_demos() -> IndexMap<String, String> {
    wigglesolve::generators::generated_demos().into_iter().map(|(file, def)| (file.to_string(), to_pretty_json(&def))).collect()
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    m.add("DefinitionError", m.py().get_type::<DefinitionError>())?;
    m.add_class::<PyMechanism>()?;
    m.add_class::<PySolveResult>()?;
    m.add_class::<PySolverComparator>()?;
    m.add_function(wrap_pyfunction!(validate, m)?)?;
    m.add_function(wrap_pyfunction!(generated_demos, m)?)?;
    Ok(())
}
