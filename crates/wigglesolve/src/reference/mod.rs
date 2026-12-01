//! Independent reference solver and the comparison against WiggleSolve.
//!
//! See `docs/solver-comparison.md`.

pub mod compare;
pub mod least_squares;
pub mod tree;

pub use compare::{BodyDeviation, ComparisonVerdict, SolverComparator, SolverComparison};
pub use tree::{TreeSolution, TreeSolver};
