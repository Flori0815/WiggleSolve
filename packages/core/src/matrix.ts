/** Small helpers for authoring column-major 4×4 matrices in definitions. */
import type { AxisName, Condition, Mat16, Vec3 } from './types.js';

export const IDENTITY_MAT16: readonly number[] = Object.freeze([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);

export const translationMat16 = (x: number, y: number, z: number): Mat16 => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];

export function rotationXMat16(a: number): Mat16 {
  const c = Math.cos(a), s = Math.sin(a);
  return [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1];
}

export function rotationYMat16(a: number): Mat16 {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1];
}

export function rotationZMat16(a: number): Mat16 {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export const getTranslation = (m: ArrayLike<number>): Vec3 => [m[12], m[13], m[14]];

/** Copy of `m` with its translation replaced. */
export function withTranslation(m: ArrayLike<number>, [x, y, z]: Vec3): Mat16 {
  const out = Array.from(m);
  out[12] = x;
  out[13] = y;
  out[14] = z;
  return out;
}

const AXES: Record<AxisName, Vec3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

export const axisVector = (axis: AxisName): Vec3 => [...AXES[axis]];

/** Principal axis closest to a direction. */
export function axisName(v: ArrayLike<number>): AxisName {
  const a = [Math.abs(v[0]), Math.abs(v[1]), Math.abs(v[2])];
  return a[0] >= a[1] && a[0] >= a[2] ? 'x' : a[1] >= a[2] ? 'y' : 'z';
}

/** Node pairs a loop condition waits for. */
export const conditionPairs = (c: Condition): Array<[string, string]> =>
  c.type === 'distance_less_than' ? [[c.nodeA, c.nodeB]] : c.pairs.map(([a, b]) => [a, b]);

/** Condition for the given pairs: a single distance for one pair, else all distances. */
export const conditionFromPairs = (pairs: Array<[string, string]>, threshold: number): Condition =>
  pairs.length === 1
    ? { type: 'distance_less_than', nodeA: pairs[0][0], nodeB: pairs[0][1], threshold }
    : { type: 'all_distances_less_than', pairs, threshold };
