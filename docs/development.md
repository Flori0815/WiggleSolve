# Development

Requirements: Node 24, Rust ≥ 1.80 (stable) with the `wasm32-unknown-unknown`
target and [wasm-pack](https://rustwasm.github.io/wasm-pack/), Python ≥ 3.10
with `pytest`.

```bash
rustup target add wasm32-unknown-unknown
cargo install wasm-pack      # or a prebuilt binary
npm ci                       # installs all workspaces
npm run build:wasm           # builds the WebAssembly core (Node + browser)
npm run dev                  # web app on http://localhost:5173
```

Re-run `npm run build:wasm` after changing Rust code that the web app, the
MCP server or the JS tests use.

| Command | What it does |
|---|---|
| `cargo test` | Rust core: unit tests, generators, reference solver, robustness, parity fixtures |
| `cargo clippy --workspace --all-targets -- -D warnings`, `cargo fmt --all` | Lint and format all crates |
| `cargo run --bin generate-demos` | Regenerates the demo files produced by the parametric generators (a test fails if they are stale) |
| `npm run build:wasm` | Builds `crates/wigglesolve-wasm` into `packages/core/wasm/{node,web}` |
| `npm run build -w @wigglesolve/core`, then `npm pack -w @wigglesolve/core` | The npm package as released (`dist/` CommonJS for Node, `dist-web/` ES modules for browsers) |
| `npm run typecheck` | Type-checks every workspace |
| `npm run lint` | ESLint for the core wrapper, UI and MCP server |
| `npm test` | Wrapper tests (`packages/core`) + JS integration tests |
| `npm run build:py` | Builds and installs the Python package from `crates/wigglesolve-py` |
| `npm run test:py` | Python API tests + Python integration tests (`test-suite/py`) against the installed package |
| `npm run build` | Builds core (WebAssembly + wrapper), web app and MCP server |

## Repository layout

| Path | Content |
|---|---|
| `crates/wigglesolve/` | Rust core — the engine ([architecture.md](architecture.md)) |
| `crates/wigglesolve-wasm/` | WebAssembly bindings |
| `crates/wigglesolve-py/` | Python bindings and package ([python.md](python.md)) |
| `packages/core/` | `@wigglesolve/core` — TypeScript wrapper over the WebAssembly build |
| `tooling-ui/` | React web app |
| `mcp-server/` | MCP server and live-session bridge ([mcp-server.md](mcp-server.md)) |
| `test-suite/` | Cross-language integration tests over the JSON fixtures |
| `demos/`, `definitions/`, `templates/` | Mechanism definitions ([definition-format.md](definition-format.md)) |
| `docs/` | Documentation |

## Conventions

- Kinematic logic goes into the Rust core, never into a binding or consumer;
  bindings only convert types.
- Every engine change comes with Rust tests; behaviour changes that move node
  positions show up in the parity test and need a deliberate fixture update.
- Documentation lives in `docs/`; the repository root holds only `README.md`.

## Continuous integration

`.github/workflows/integration-tests.yml` runs on every pull request:

- `checks`: builds the WebAssembly core, then type-check, lint, wrapper tests,
  JS integration tests, Python package build and Python tests;
- `rust`: `cargo fmt --check`, `cargo clippy -D warnings`, `cargo test`.

`builds.yml` builds the downloadable files — Python wheels for Linux and
Windows (x86_64, arm64, each tested on a native runner of its architecture),
the sdist, the npm package and the browser zip — on pull requests and pushes
to `main` that touch the core, and publishes them as a GitHub Release on tags
`v*` ([downloads.md](downloads.md)). `deploy.yml` runs the checks on `main` and publishes the web
app to GitHub Pages.
