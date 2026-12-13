// Builds crates/wigglesolve-wasm for Node (wasm/node) and the browser (wasm/web).
// Needs Rust with the wasm32-unknown-unknown target and wasm-pack.
import { execFileSync } from 'node:child_process';
import { rmSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const pkg = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const crate = resolve(pkg, '../../crates/wigglesolve-wasm');
for (const target of ['nodejs', 'web']) {
  const outDir = resolve(pkg, 'wasm', target === 'nodejs' ? 'node' : 'web');
  execFileSync('wasm-pack', ['build', crate, '--release', '--target', target, '--out-dir', outDir, '--no-pack'], { stdio: 'inherit' });
  // wasm-pack ignores its whole output for git; the npm package must ship it (git ignores wasm/ at the package level).
  rmSync(resolve(outDir, '.gitignore'), { force: true });
}
