/** Browser entry point: `await init()` once before using the core. */
import { setBackend } from './backend';
import type { WasmModule } from './backend';
import load, * as module from '../wasm/web/wigglesolve_wasm.js';

export * from './api';

let ready: Promise<void> | null = null;

/** Fetches and instantiates the WebAssembly module (idempotent). */
export function init(): Promise<void> {
  ready ??= load().then(() => setBackend(module as unknown as WasmModule));
  return ready;
}
