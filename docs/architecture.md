# Architecture

WiggleSolve is a monorepo with **one engine** and several thin consumers.
All kinematics, validation, I/O and simulation state live in the Rust core;
everything else only adapts it to a medium (browser, MCP, Python, tests).

```
                    ┌──────────────────────────────────────────┐
                    │  crates/wigglesolve   (Rust, f64)        │
                    │  math · model · definition · solver ·    │
                    │  mechanism · reference · visual ·        │
                    │  compose · generators · format           │
                    └─────────────▲───────────────▲────────────┘
                                  │               │
        crates/wigglesolve-wasm (wasm-bindgen)   crates/wigglesolve-py (PyO3, abi3)
                                  │               │
          packages/core = @wigglesolve/core       wigglesolve (Python wheels)
          (TypeScript wrapper, Node + browser)     │
            │            │            │            test-suite/py
       tooling-ui    mcp-server   test-suite/js
```

## Rust core

| Module | Content |
|---|---|
| `math` | `Vec3`, `Mat4` (column-major), `Axis`, small dense linear algebra |
| `model` | `Joint`, `Node`, `Body`, `System` (forward kinematics, joint deltas, LookAt), `Snapshot` |
| `definition` | serde schema with `[path] message` validation, initial assembly, `build_system`, `serialize` ([definition-format.md](definition-format.md)) |
| `solver` | Loops of `align_node` / `close_loops` operations until their conditions hold |
| `mechanism` | `Mechanism` facade: drive (stepwise, 5 % of the travel), groups, poses, definition ↔ simulation lifecycle, joint frames |
| `reference` | Independent tree solver with bounded Levenberg–Marquardt and `SolverComparator` ([solver-comparison.md](solver-comparison.md)) |
| `visual`, `compose`, `generators` | Mesh builders, prefix/merge of definitions, flap / hinged-surface / widebody-wing generators ([high-lift-systems.md](high-lift-systems.md)) |
| `format` | JSON in the repository style (numeric arrays on one line, numbers as JavaScript writes them) |

Lower modules never use higher ones. `Mechanism::solve` never fails: it
returns `{ converged, error?, jointsAtLimit }`, so a half-built definition
cannot crash a front end (`tests/incomplete.rs`).

Tests (`cargo test`): unit tests, generators (generated demo files must match
`demos/` byte for byte), reference solver, robustness against incomplete
definitions, and **parity** — `tests/parity.rs` drives every file in `demos/`
and `definitions/` through a fixed scenario and compares convergence,
mobility and all node positions of both solvers with
`tests/fixtures/parity.json`, frozen from the former TypeScript core. All
mechanisms agree to within 7·10⁻⁵ m (the single-precision noise of that core
on the 30 m wing).

## Bindings

| Crate / package | Medium | Interface |
|---|---|---|
| `crates/wigglesolve-wasm` + `packages/core` (`@wigglesolve/core`) | Browser, Node | `wasm-bindgen`; structured data as JSON, per-frame state (body / node transforms, joint values) as `Float64Array`s. The TypeScript wrapper adds types, a `Mechanism` class with a cached `SystemView` snapshot, editing helpers on the definition, and `SolverComparator`. `npm run build:wasm` builds `wasm/node` (CommonJS) and `wasm/web` (ES module, `await init()`); the wrapper compiles to `dist/` (Node) and `dist-web/` (browser), selected by the package's `exports`. |
| `crates/wigglesolve-py` | Python | PyO3, one abi3 wheel per platform ([python.md](python.md)) |

### The `Mechanism` in TypeScript

```ts
import { init, Mechanism } from '@wigglesolve/core';
await init();                                   // browser only; no-op in Node
const m = Mechanism.fromDefinition(json);       // validate + build (throws DefinitionError)
m.definition.system.bodies[0].transform = …;     // edit the definition …
m.refresh();                                    // … and rebuild (returns issues, keeps the last good build)
m.startSimulation();                            // freeze the definition pose
m.drive('j1', 0.4);                             // → SolveResult
m.system.nodes.get('tip')!.absolute;            // snapshot for rendering
m.stopSimulation();
const json2 = m.toDefinition();                 // explicit body placements
m.free();                                       // release WebAssembly memory
```

While not simulating, `definition` is the single source of truth: editors
change it and call `refresh()`. While simulating, all state lives in the core.

## Consumers

- **tooling-ui** — React + three.js. `useMechanism` owns the `Mechanism` and a
  `version` counter; editors change `mechanism.definition` and call
  `onChange` (which rebuilds); simulate-mode panels drive through the core.
  `main.tsx` awaits `init()` before the first render. Structure:

  | Folder | Content |
  |---|---|
  | `components/common` | Generic building blocks: `Section`, `Card`, fields, id input |
  | `components/editor` | Edit-mode panels on the definition: bodies & nodes, actuators, solver loops |
  | `components/simulation` | Simulate-mode panels: drives, poses, solver comparison |
  | `components/viewport` | three.js scene: renderer, actuator gizmos, joint axes, reference overlay, camera framing |
  | `hooks`, `utils` | `useMechanism`, `useExpanded`, unit formatting |

  The viewport only receives the `SystemView` snapshot and derived
  `ActuatorView`s; it never changes the mechanism.
- **mcp-server** — MCP tools that edit a JSON session and validate/solve it via
  `@wigglesolve/core` (compiled wrapper + Node WebAssembly build).
- **test-suite/js** — integration tests over `definitions/` and `demos/`.
- **wigglesolve (Python)** — the PyO3 package; **test-suite/py** runs the JSON
  fixtures against it.

## Review findings and decisions

The first architecture review (on the former TypeScript core) found the
following; the resolutions carried over into the Rust core:

| Finding | Resolution |
|---|---|
| Definition → system loading was implemented three times (UI hook, MCP tool, JS test loader) plus once in Python tests | One loader (`definition::build_system` in the Rust core) |
| Actuator driving, snapshot/restore and the definition/simulation lifecycle lived in React hooks and `useEffect`s | Moved into `Mechanism` and `system/snapshot.ts` |
| Actuator state duplicated in React state (`UIActuator`) next to the definition | Actuators are `ActuatorDef`s on the mechanism; drive values are owned by the mechanism |
| The UI created joints during render and stored UI config on core operations | Joints are created by `Mechanism.addAlignStep`; the UI derives its view from the joint |
| Deleting a body left its nodes in `system.nodes` | `KinematicSystem.removeBody/removeNode` |
| Joint axes other than `+x/+y/+z` silently rotated about `+z` | `Matrix4x4.rotateAxis` (Rodrigues) used by `Joint.getTransformMatrix` |
| Package named `core-js` (collides with the well-known npm polyfill) and marked `"type": "module"` while emitting CommonJS — the MCP server crashed on start | Renamed to `@wigglesolve/core`, CommonJS package |
| UI `typecheck` script checked nothing (`tsc --noEmit` on a solution tsconfig) and the UI was not `strict` | `tsc -p tsconfig.app.json`, `strict: true` |
| Core unit tests and Python unit tests were not run in CI | CI runs the Rust tests, the wrapper tests, both integration suites and the Python tests |
| Unused code and boilerplate (`Link`, Vite template README/assets, `zod` in UI/MCP deps) | Removed |
| Definitions could not be exported; body placement was implicit | `serializeDefinition` writes optional explicit `transform` per body |
| Two engines (TypeScript and a Python port) had to be kept in step by hand, the Python port lacked validation, the `Mechanism` and the reference solver | One Rust core, compiled to WebAssembly and to a Python extension; the former TypeScript behaviour is frozen as golden parity data |
