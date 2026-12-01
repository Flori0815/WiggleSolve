/*
 * Bounded Levenberg–Marquardt least squares.
 *
 * Ported to TypeScript from SolidCraft, crates/doc/src/joints.rs
 * (`jacobian`, `least_squares`, `bounded_step`, `largest`, `STALLED`,
 * `MAX_STALLED`), https://github.com/tangency-labs/solidcraft at commit
 * 3076c9e04f8b317e12c4100e7cc1867662670a10. Used under the MIT License
 * (SolidCraft is dual-licensed MIT OR Apache-2.0):
 *
 *   Copyright (c) 2026 SolidCraft contributors
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 *
 * Changes: translated from Rust; the residual returns `null` instead of `None`;
 * iteration counts are reported. The numerics are unchanged.
 */
import { solveLinear } from '../../math/linalg';

/** Residual function: values that should all become zero, or null when undefined. */
export type Residual = (x: number[]) => number[] | null;

/** A least squares step that leaves more than this share of the squared gaps has hardly got closer. */
const STALLED = 0.99;
/** That many stalled steps in a row end the solve. */
const MAX_STALLED = 3;
const MAX_ITERATIONS = 50;

export function largest(r: number[]): number {
  return r.reduce((m, v) => Math.max(m, Math.abs(v)), 0);
}

const norm = (r: number[]) => r.reduce((s, v) => s + v * v, 0);

/** The Jacobian of `f` (`m` values) at `x` by central differences, row-major. */
export function jacobian(f: Residual, x: number[], m: number): number[] | null {
  const H = 1e-6;
  const n = x.length;
  const jac = new Array<number>(m * n).fill(0);
  for (let k = 0; k < n; k++) {
    const xp = [...x];
    const xm = [...x];
    xp[k] += H;
    xm[k] -= H;
    const rp = f(xp);
    const rm = f(xm);
    if (!rp || !rm) return null;
    for (let i = 0; i < m; i++) jac[i * n + k] = (rp[i] - rm[i]) / (2 * H);
  }
  return jac;
}

/**
 * One damped Gauss–Newton step `d` from `x` (damped normal equations `damped`,
 * `g` = −Jᵀr) that stays within `bounds`: a value the step would take past a
 * bound is held there and the step solved again for the others; a held value
 * is let go where the step does better with it moving back inside.
 */
export function boundedStep(damped: number[][], g: number[], x: number[], bounds: Array<[number, number]>): number[] | null {
  const n = x.length;
  const held: Array<[number, boolean] | null> = new Array(n).fill(null);
  let last: number[] | null = null;
  for (let pass = 0; pass < 3 * n + 3; pass++) {
    const a = damped.map(row => [...row]);
    const rhs = [...g];
    held.forEach((h, p) => {
      if (!h) return;
      const [d] = h;
      for (let q = 0; q < n; q++) {
        if (q === p) continue;
        rhs[q] -= a[q][p] * d;
        a[q][p] = 0;
        a[p][q] = 0;
      }
      a[p][p] = 1;
      rhs[p] = d;
    });
    const d = solveLinear(a, rhs);
    if (!d) return null;
    let changed = false;
    for (let p = 0; p < n; p++) {
      if (held[p]) continue;
      const [lo, hi] = bounds[p];
      if (x[p] + d[p] < lo) {
        held[p] = [lo - x[p], true];
        changed = true;
      } else if (x[p] + d[p] > hi) {
        held[p] = [hi - x[p], false];
        changed = true;
      }
    }
    if (!changed) {
      for (let p = 0; p < n; p++) {
        const h = held[p];
        if (!h) continue;
        const slope = damped[p].reduce((s, v, q) => s + v * d[q], 0) - g[p];
        if ((h[1] && slope < 0) || (!h[1] && slope > 0)) {
          held[p] = null;
          changed = true;
        }
      }
    }
    if (!changed) return d;
    last = d;
  }
  return last;
}

export interface LeastSquaresResult {
  converged: boolean;
  iterations: number;
  /** Largest absolute residual at the end. */
  residual: number;
}

/**
 * Levenberg–Marquardt: moves `x` (in place, kept within `bounds`) until every
 * value of `f` is within `tol` of zero.
 */
export function leastSquares(f: Residual, x: number[], bounds: Array<[number, number]>, tol: number): LeastSquaresResult {
  const n = x.length;
  let r = f(x);
  if (!r) return { converged: false, iterations: 0, residual: Infinity };
  if (n === 0) return { converged: largest(r) <= tol, iterations: 0, residual: largest(r) };
  let lambda = 1e-3;
  let stalled = 0;
  let iterations = 0;
  const done = (rr: number[]) => ({ converged: largest(rr) <= tol, iterations, residual: largest(rr) });
  for (; iterations < MAX_ITERATIONS; iterations++) {
    if (largest(r) <= tol) return done(r);
    const m = r.length;
    const jac = jacobian(f, x, m);
    if (!jac) return { converged: false, iterations, residual: largest(r) };
    const jtj = Array.from({ length: n }, () => new Array<number>(n).fill(0));
    const g = new Array<number>(n).fill(0);
    for (let i = 0; i < m; i++) {
      for (let p = 0; p < n; p++) {
        const a = jac[i * n + p];
        if (a === 0) continue;
        g[p] -= a * r[i];
        for (let q = p; q < n; q++) jtj[p][q] += a * jac[i * n + q];
      }
    }
    for (let p = 0; p < n; p++) for (let q = 0; q < p; q++) jtj[p][q] = jtj[q][p];
    let stepped = false;
    while (lambda < 1e12) {
      const damped = jtj.map((row, p) => row.map((v, q) => (p === q ? v + lambda * (1 + jtj[p][p]) : v)));
      const d = boundedStep(damped, g, x, bounds);
      if (d) {
        const next = x.map((v, p) => Math.min(bounds[p][1], Math.max(bounds[p][0], v + d[p])));
        const rn = f(next);
        if (rn && norm(rn) < norm(r)) {
          stalled = norm(rn) > STALLED * norm(r) ? stalled + 1 : 0;
          x.splice(0, n, ...next);
          r = rn;
          lambda = Math.max(lambda / 3, 1e-9);
          stepped = true;
          break;
        }
      }
      lambda *= 4;
    }
    if (!stepped || (stalled >= MAX_STALLED && largest(r) > tol)) {
      iterations++;
      return done(r);
    }
  }
  return done(r);
}
