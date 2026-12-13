# Downloads

The *Builds* workflow (`.github/workflows/builds.yml`) packages the Rust core
for Python and for JavaScript / WebAssembly.

## Where to get them

| Source | What you get |
|---|---|
| **GitHub Releases** (tags `v<version>`) | All files below, attached to the release |
| **Actions → Builds → latest run on `main` → Artifacts** | The same files from the latest change (kept 90 days); needs a GitHub login |

| File | For | Platforms |
|---|---|---|
| `wigglesolve-core-<version>.tgz` | npm package `@wigglesolve/core`: Node (CommonJS) and browsers / bundlers (ES modules), with TypeScript types | **any** — WebAssembly does not depend on the CPU or OS |
| `wigglesolve-web-<version>.zip` | Browser build without a bundler: ES modules + `.wasm` | **any** browser with WebAssembly |
| `wigglesolve-<version>-cp310-abi3-manylinux_2_17_x86_64.manylinux2014_x86_64.whl` | Python ≥ 3.10 | Linux x86_64 (glibc ≥ 2.17) |
| `wigglesolve-<version>-cp310-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl` | Python ≥ 3.10 | Linux arm64 |
| `wigglesolve-<version>-cp310-abi3-win_amd64.whl` | Python ≥ 3.10 | Windows x64 |
| `wigglesolve-<version>-cp310-abi3-win_arm64.whl` | Python ≥ 3.10 | Windows arm64 |
| `wigglesolve-<version>.tar.gz` | Python source distribution (builds with Rust ≥ 1.80) | anything else, e.g. macOS |

In the artifact list the files are grouped as `wasm` (npm package and zip),
`wheel-<platform>-<arch>` and `sdist`.

## WebAssembly

The engine compiles to one `wigglesolve_wasm_bg.wasm` that runs unchanged on
x86_64 and arm64, under Windows, Linux and macOS. The package ships two
loaders for it: `wasm/node` (synchronous, CommonJS) and `wasm/web`
(`fetch` + `await init()`, ES module).

### Node or a bundler (Vite, webpack, esbuild)

```bash
npm install ./wigglesolve-core-0.2.0.tgz
```

```ts
import { init, Mechanism } from '@wigglesolve/core';   // browser build via the "browser" export condition

await init();                                           // fetches the .wasm in browsers; no-op in Node
const m = Mechanism.fromDefinition(definitionJson);
m.startSimulation();
const r = m.drive('gra_1', 0.5);                        // { converged, error?, jointsAtLimit? }
m.system.nodes.get('flap_1_lug')!.absolute;             // 4×4 column-major world frame
```

In Node, `require('@wigglesolve/core')` works the same (CommonJS); `init()`
is optional there. Bundlers must copy the `.wasm` as an asset — Vite does this
on its own.

### Browser without a bundler

Unzip `wigglesolve-web-<version>.zip` next to your page, keep its layout
(`dist-web/` and `wasm/web/` side by side) and serve it over HTTP (browsers do
not load WebAssembly from `file://`):

```html
<script type="module">
  import { init, Mechanism } from './wigglesolve-web/dist-web/web.js';
  await init();
  const m = Mechanism.fromDefinition(await (await fetch('./mechanism.json')).text());
  m.startSimulation();
  console.log(m.drive('gra_1', 0.5));
</script>
```

The API is described in [architecture.md](architecture.md#the-mechanism-in-typescript).

## Python

```bash
pip install wigglesolve --no-index --find-links <folder with the wheel>
```

pip picks the wheel that matches the machine. See [python.md](python.md) for the API.

## Making a release

1. Set the same version in `Cargo.toml` (`[workspace.package]`) and
   `packages/core/package.json`.
2. Tag the merge commit on `main` with `v<version>` and push the tag.

The workflow builds and tests everything, checks that the tag matches both
versions, and creates the GitHub Release with all files.
