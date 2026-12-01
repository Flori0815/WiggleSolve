# Python package

`wigglesolve` is the Rust core (`crates/wigglesolve`) compiled as a Python
extension with PyO3 (`crates/wigglesolve-py`). It is an abi3 module: one wheel
per platform serves every CPython ≥ 3.10.

## Install

| Way | Command |
|---|---|
| From source (needs Rust ≥ 1.80) | `pip install ./crates/wigglesolve-py` (or `npm run build:py`) |
| Development build into a virtualenv | `pip install maturin && maturin develop --release -m crates/wigglesolve-py/Cargo.toml` |
| Prebuilt wheel | download the `wheel-<platform>-<arch>` artifact of the *Python wheels* workflow, then `pip install wigglesolve --no-index --find-links <dir>` |

Wheels built and tested by CI:

| Platform | Architecture | Wheel tag | Tested on |
|---|---|---|---|
| Linux (glibc ≥ 2.17) | x86_64 | `cp310-abi3-manylinux_2_17_x86_64` | Python 3.10, 3.13 |
| Linux (glibc ≥ 2.17) | aarch64 | `cp310-abi3-manylinux_2_17_aarch64` | Python 3.12 (native arm64 runner) |
| Windows | x64 | `cp310-abi3-win_amd64` | Python 3.10, 3.13 |
| Windows | arm64 | `cp310-abi3-win_arm64` | Python 3.12 (native arm64 runner) |

## API

```python
import wigglesolve as ws

m = ws.Mechanism.load("demos/widebody_wing.json")   # or Mechanism.from_json(text)
m.start_simulation()                                  # freeze the definition pose
r = m.drive_group("Flaps", 0.6)                       # SolveResult, truthy when converged
r.converged, r.error, r.joints_at_limit

m.drive("spoiler1_actuator", 0.05)                    # one actuator
m.drive_to({"ibflap_gra_1": 0.8, "ibflap_gra_2": 0.6})  # several at once
m.capture_pose("Landing"); m.blend_poses("Neutral", "Landing", 0.5)

m.joint_values()          # {joint id: value}
m.node_positions()        # {node id: (x, y, z)}
m.body_transform("wing")  # 16 values, column-major
m.to_json()               # definition with explicit body placements

cmp = ws.SolverComparator(m)          # independent reference solver
cmp.update(m, m.drive_group("Flaps", 0.8))["verdict"]   # "agree", "differ", …
```

| Function / class | Purpose |
|---|---|
| `Mechanism` | Load, drive (`drive`, `drive_to`, `drive_group`), poses, simulation lifecycle, state queries, `to_json` |
| `SolveResult` | `converged`, `error`, `joints_at_limit` |
| `SolverComparator` | Reference solution and deviation (see [solver-comparison.md](solver-comparison.md)) |
| `validate(text)` | List of `[path] message` issues, empty when valid |
| `generated_demos()` | JSON of the demos produced by the parametric generators |
| `DefinitionError` | Raised for invalid definitions (`ValueError`); unknown ids raise `KeyError` |

Type stubs ship with the package (`_native.pyi`, `py.typed`).

The API mirrors the Rust `Mechanism`; drives move large steps in increments of
5 % of the travel so closed loops stay on their assembly branch.
