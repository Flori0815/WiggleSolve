"""Thin test helper: load a definition file, run its sequence, report the result."""
from wigglesolve import Mechanism


def load_and_run(definition_path):
    m = Mechanism.load(definition_path)
    result = m.solve()
    return {
        'converged': result.converged,
        'joint_values': m.joint_values(),
        'node_positions': m.node_positions(),
    }
