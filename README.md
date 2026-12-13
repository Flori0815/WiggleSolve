# WiggleSolve

WiggleSolve is an iterative kinematics solver built on **rigid-body groups** and
explicit solving operations. One Rust core serves the web app (WebAssembly),
the MCP server and Python.

Instead of a fixed parent–child chain, a mechanism is a set of rigid bodies,
each carrying coordinate frames (nodes). Manual **actuators** move groups of
bodies about a pivot; a **solving sequence** of loops and `align_node` steps
then closes the remaining geometric constraints (e.g. a drive strut that must
meet its attachment lug). This makes closed loops and redundant drives easy to
express.

## Quick start

Needs Node 24 and Rust with `wasm-pack` (see [docs/development.md](docs/development.md)).

```bash
npm ci
npm run build:wasm # compile the Rust core to WebAssembly
npm run dev        # web app on http://localhost:5173
cargo test         # engine tests
npm test           # wrapper + integration tests
```

In the web app, pick a demo, switch to **Simulate** and move the actuator
sliders; the solver re-closes all loops on every change.

## Python

```bash
pip install ./crates/wigglesolve-py      # or a prebuilt wheel, see docs/downloads.md
```

```python
import wigglesolve as ws

m = ws.Mechanism.load("demos/dropped_hinge_flap.json")
m.start_simulation()
m.drive_to({"gra_1": 0.5, "gra_2": 0.5})
print(m.joint_value("hinge_1_z"), m.node_position("flap_1_lug"))
```

See [docs/python.md](docs/python.md). Prebuilt wheels (Linux, Windows; x86_64,
arm64) and the WebAssembly package for JavaScript (one build for every
architecture) are listed in [docs/downloads.md](docs/downloads.md).

## Core concepts

| Concept | Meaning |
|---|---|
| Rigid body | A group of nodes that move together |
| Node | A coordinate frame (4×4 SE(3) matrix), local to its body or global |
| Joint | One degree of freedom (revolute / prismatic) with limits |
| Actuator | A manual drive moving bodies about a pivot node |
| Sequence | Loops of `align_node` steps that run until a distance condition holds |
| LookAt | Definition-time alignment of a node's axis toward another node |

## Repository

| Path | Content |
|---|---|
| `crates/wigglesolve/` | Rust core — the single engine implementation |
| `crates/wigglesolve-wasm/`, `packages/core/` | WebAssembly build and its TypeScript wrapper `@wigglesolve/core` (web app, MCP server) |
| `crates/wigglesolve-py/` | Python package `wigglesolve` (PyO3 wheels for Linux and Windows, x86_64 and arm64) |
| `tooling-ui/` | React + three.js web app |
| `mcp-server/` | MCP server for agent-driven modelling |
| `test-suite/` | Cross-language integration tests |
| `demos/`, `definitions/`, `templates/` | Mechanism definitions (JSON) |
| `docs/` | Documentation |

## Documentation

- [Web app guide](docs/user-guide.md)
- [Architecture](docs/architecture.md)
- [Definition format](docs/definition-format.md)
- [Development](docs/development.md)
- [Python package](docs/python.md)
- [Downloads (wheels, WebAssembly)](docs/downloads.md)
- [MCP server & templates](docs/mcp-server.md)
- [High-lift & control surfaces](docs/high-lift-systems.md)
- [Solver comparison](docs/solver-comparison.md)
- [Third-party notices](docs/third-party-notices.md)
