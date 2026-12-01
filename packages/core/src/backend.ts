/**
 * The WebAssembly module (`crates/wigglesolve-wasm`), built by wasm-pack for
 * Node (`wasm/node`) and the browser (`wasm/web`). The entry points `node.ts`
 * and `web.ts` install the matching build here.
 */
export interface WasmMechanismHandle {
  free(): void;
  toJson(): string;
  bodyIds(): string[];
  nodeIds(): string[];
  jointIds(): string[];
  structureJson(): string;
  bodyTransforms(): Float64Array;
  nodeTransforms(): Float64Array;
  jointValues(): Float64Array;
  actuatorValue(id: string): number;
  actuatorLimits(id: string): Float64Array;
  actuatorGroupsJson(): string;
  groupFraction(group: string): number;
  solve(): string;
  drive(id: string, value: number): string;
  driveTo(targets: string): string;
  driveGroup(group: string, fraction: number): string;
  posesJson(): string;
  capturePose(name?: string | null): string;
  renamePose(from: string, to: string): boolean;
  removePose(name: string): void;
  blendPoses(from: string, to: string, t: number): string;
  isSimulating(): boolean;
  startSimulation(): string;
  stopSimulation(): void;
  jointFramesJson(): string;
}

export interface WasmComparatorHandle {
  free(): void;
  update(mechanism: WasmMechanismHandle, result: string): string;
}

export interface WasmModule {
  WasmMechanism: { fromJson(text: string): WasmMechanismHandle };
  WasmComparator: new (mechanism: WasmMechanismHandle) => WasmComparatorHandle;
  validate(text: string): string;
  formatJson(text: string): string;
  generatedDemosJson(): string;
  meshFromWorldTriangles(bodyTransform: Float64Array, positions: Float64Array, scale: number): string;
  version(): string;
}

let backend: WasmModule | null = null;

export function setBackend(module: WasmModule): void {
  backend = module;
}

export function wasm(): WasmModule {
  if (!backend) throw new Error('WiggleSolve core not initialised: await init() from @wigglesolve/core first');
  return backend;
}

/** Errors thrown by the module are JSON `{kind, message, issues}`. */
export interface CoreError {
  kind: 'definition' | 'parameters' | 'unknown' | 'solve';
  message: string;
  issues: string[];
}

export function parseCoreError(e: unknown): CoreError {
  if (typeof e === 'string') {
    try {
      return JSON.parse(e) as CoreError;
    } catch {
      return { kind: 'solve', message: e, issues: [e] };
    }
  }
  const message = e instanceof Error ? e.message : String(e);
  return { kind: 'solve', message, issues: [message] };
}
