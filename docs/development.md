# Development

Requirements: Node 24, Python ≥ 3.10 with `pytest`, Rust ≥ 1.80 (stable).

```bash
npm ci              # installs all workspaces
npm run dev         # web app on http://localhost:5173
```

| Command | What it does |
|---|---|
| `npm run typecheck` | Type-checks every workspace |
| `npm run lint` | ESLint for core, UI and MCP server |
| `npm test` | Core unit tests + JS integration tests |
| `npm run test:coverage -w @wigglesolve/core` | Core unit tests with the 100 % coverage gate used by CI |
| `npm run build:py` | Builds and installs the Python package from `crates/wigglesolve-py` (needs Rust) |
| `npm run test:py` | Python API tests (`crates/wigglesolve-py/tests`) + Python integration tests (`test-suite/py`) against the installed package |
| `npm run build` | Builds core, web app and MCP server |
| `npm run generate:demos -w @wigglesolve/core` | Regenerates demo files produced by parametric generators (a test fails if they are stale) |
| `cargo test` | Rust core: unit tests, generators, reference solver and parity with the TypeScript core |
| `cargo run --bin generate-demos` | Same demo files from the Rust generators (byte-identical; a Rust test fails if they are stale) |
| `npx tsx scripts/parity-fixtures.ts` (in `core-js/`) | Re-freezes `crates/wigglesolve/tests/fixtures/parity.json` from the TypeScript core |

## Repository layout

| Path | Content |
|---|---|
| `core-js/` | `@wigglesolve/core` — the engine (see [architecture.md](architecture.md)) |
| `crates/wigglesolve/` | Rust core (see [architecture.md](architecture.md#rust-core)) |
| `crates/wigglesolve-py/` | Python bindings and package ([python.md](python.md)) |
| `tooling-ui/` | React web app |
| `mcp-server/` | MCP server and live-session bridge ([mcp-server.md](mcp-server.md)) |
| `test-suite/` | Cross-language integration tests over the JSON fixtures |
| `demos/`, `definitions/`, `templates/` | Mechanism definitions ([definition-format.md](definition-format.md)) |
| `docs/` | Documentation |

## Conventions

- Kinematic logic goes into the core, never into a consumer.
- Every core change keeps 100 % statement/line/function coverage.
- Engine features are implemented once, in `crates/wigglesolve`; bindings only
  convert types.
- Documentation lives in `docs/`; the repository root holds only `README.md`.

## Continuous integration

`.github/workflows/integration-tests.yml` runs on every pull request:
type-check, lint, core coverage gate, JS integration tests, Python tests, and
`cargo fmt --check`, `cargo clippy -D warnings` and `cargo test` for the Rust core.
`python-wheels.yml` builds the wheels for Linux and Windows (x86_64, arm64)
and tests each on a native runner of its architecture; on tags `v*` and on
demand as well.
`deploy.yml` runs the same checks on `main` and publishes the web app to
GitHub Pages.
