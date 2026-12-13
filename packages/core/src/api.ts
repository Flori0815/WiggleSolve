/** Everything both entry points (`node.ts`, `web.ts`) export. */
import { wasm } from './backend.js';
import type { Mat16, MechanismDefinition, MeshVisual } from './types.js';

export type MeshStyle = Pick<MeshVisual, 'color' | 'opacity'>;

export * from './types.js';
export * from './matrix.js';
export { DefinitionError, Mechanism, SolverComparator } from './mechanism.js';
export type { BodyView, ElementKind, JointView, NodeView, SystemView } from './mechanism.js';

/** Validation issues (`[path] message`); empty when the definition is valid. */
export function validateDefinition(input: unknown): string[] {
  return JSON.parse(wasm().validate(typeof input === 'string' ? input : JSON.stringify(input)));
}

export type SafeParseResult = { success: true; definition: MechanismDefinition } | { success: false; issues: string[] };

/** Validates without throwing. */
export function safeParseDefinition(input: unknown): SafeParseResult {
  const issues = validateDefinition(input);
  if (issues.length) return { success: false, issues };
  const definition = (typeof input === 'string' ? JSON.parse(input) : structuredClone(input)) as MechanismDefinition;
  return { success: true, definition };
}

/** Repository-style JSON: 2-space indentation, numeric arrays on one line. */
export function formatDefinition(definition: unknown): string {
  return wasm().formatJson(JSON.stringify(definition));
}

/** Demo files produced by the parametric generators. */
export function generatedDemos(): Record<string, MechanismDefinition> {
  return JSON.parse(wasm().generatedDemosJson());
}

/**
 * Visual from world-space triangle soup (e.g. an STL of the reference pose) in
 * the frame of a body placed at `bodyTransform`; `scale` converts file units.
 */
export function meshFromWorldTriangles(bodyTransform: Mat16, positions: ArrayLike<number>, options: MeshStyle & { scale?: number } = {}): MeshVisual {
  const { scale = 1, ...style } = options;
  const mesh = JSON.parse(wasm().meshFromWorldTriangles(Float64Array.from(bodyTransform), Float64Array.from(positions), scale)) as MeshVisual;
  return { ...mesh, ...style };
}

export const coreVersion = (): string => wasm().version();
