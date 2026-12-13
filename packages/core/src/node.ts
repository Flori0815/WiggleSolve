/** Node entry point: the WebAssembly module loads synchronously. */
import { setBackend } from './backend.js';
import type { WasmModule } from './backend.js';

// eslint-disable-next-line @typescript-eslint/no-require-imports
setBackend(require('../wasm/node/wigglesolve_wasm.js') as WasmModule);

export * from './api.js';

/** No-op in Node (the module is ready on import); exists for parity with the browser build. */
export async function init(): Promise<void> {}
