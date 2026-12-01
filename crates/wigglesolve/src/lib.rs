//! WiggleSolve: an iterative kinematics engine built on rigid-body groups and
//! explicit solving sequences, with an independent reference solver.
//!
//! The crate is the single implementation behind the Python package and the
//! WebAssembly module used by the web app.

// Numeric kernels index several arrays in lock-step; `Vec3::add/sub` are plain
// methods to keep the API free of operator overloading surprises.
// `!(a > b)` checks deliberately reject NaN too.
#![allow(clippy::needless_range_loop, clippy::should_implement_trait, clippy::neg_cmp_op_on_partial_ord)]

pub mod compose;
pub mod definition;
pub mod format;
pub mod generators;
pub mod math;
pub mod mechanism;
pub mod model;
pub mod reference;
pub mod solver;
pub mod visual;

/// Errors of the engine.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// The definition is invalid; each issue names its path.
    Definition(Vec<String>),
    /// A solving step could not run (e.g. a missing node).
    Solve(String),
    /// An unknown actuator, pose or other element was addressed.
    Unknown(String),
    /// Invalid generator parameters.
    Parameters(Vec<String>),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Definition(issues) => write!(f, "Invalid mechanism definition:\n  {}", issues.join("\n  ")),
            Error::Solve(m) => write!(f, "Solve error: {m}"),
            Error::Unknown(m) => write!(f, "{m}"),
            Error::Parameters(issues) => write!(f, "Invalid parameters: {}", issues.join("; ")),
        }
    }
}

impl std::error::Error for Error {}
