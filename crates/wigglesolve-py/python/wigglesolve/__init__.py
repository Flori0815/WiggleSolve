"""WiggleSolve kinematics engine (native Rust core).

>>> import wigglesolve as ws
>>> m = ws.Mechanism.load("demos/dropped_hinge_flap.json")
>>> m.start_simulation().converged
True
>>> bool(m.drive("gra_1", 0.5))
True
"""
from ._native import (
    DefinitionError,
    Mechanism,
    SolveResult,
    SolverComparator,
    __version__,
    generated_demos,
    validate,
)

__all__ = [
    "DefinitionError",
    "Mechanism",
    "SolveResult",
    "SolverComparator",
    "__version__",
    "generated_demos",
    "validate",
]
