//! Bounded Levenberg–Marquardt least squares.
//!
//! Adapted from SolidCraft, `crates/doc/src/joints.rs` (`jacobian`,
//! `least_squares`, `bounded_step`, `largest`, `STALLED`, `MAX_STALLED`),
//! <https://github.com/tangency-labs/solidcraft> at commit
//! 3076c9e04f8b317e12c4100e7cc1867662670a10. Used under the MIT License
//! (SolidCraft is dual-licensed MIT OR Apache-2.0):
//!
//! ```text
//! Copyright (c) 2026 SolidCraft contributors
//!
//! Permission is hereby granted, free of charge, to any person obtaining a copy
//! of this software and associated documentation files (the "Software"), to deal
//! in the Software without restriction, including without limitation the rights
//! to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
//! copies of the Software, and to permit persons to whom the Software is
//! furnished to do so, subject to the following conditions:
//!
//! The above copyright notice and this permission notice shall be included in all
//! copies or substantial portions of the Software.
//!
//! THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//! IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//! FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//! AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//! LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
//! OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
//! SOFTWARE.
//! ```
//!
//! Changes: dense `Vec<Vec<f64>>` matrices instead of SolidCraft's `linalg::Mat`;
//! the iteration count and final residual are reported. The numerics are unchanged.

use crate::math::linalg;

/// A least squares step that leaves more than this share of the squared gaps has hardly got closer.
const STALLED: f64 = 0.99;
/// That many stalled steps in a row end the solve.
const MAX_STALLED: usize = 3;
const MAX_ITERATIONS: usize = 50;

pub fn largest(r: &[f64]) -> f64 {
    r.iter().fold(0.0f64, |m, v| m.max(v.abs()))
}

fn norm(r: &[f64]) -> f64 {
    r.iter().map(|v| v * v).sum()
}

/// The Jacobian of `f` (`m` values) at `x` by central differences, row-major.
pub fn jacobian(f: &mut dyn FnMut(&[f64]) -> Option<Vec<f64>>, x: &[f64], m: usize) -> Option<Vec<f64>> {
    const H: f64 = 1e-6;
    let n = x.len();
    let mut jac = vec![0.0; m * n];
    for k in 0..n {
        let (mut xp, mut xm) = (x.to_vec(), x.to_vec());
        xp[k] += H;
        xm[k] -= H;
        let (rp, rm) = (f(&xp)?, f(&xm)?);
        for (i, (a, b)) in rp.iter().zip(&rm).enumerate().take(m) {
            jac[i * n + k] = (a - b) / (2.0 * H);
        }
    }
    Some(jac)
}

/// One damped Gauss–Newton step that stays within `bounds`: a value the step
/// would take past a bound is held there and the step solved again for the
/// others; a held value is let go where the step does better moving back inside.
pub fn bounded_step(damped: &[Vec<f64>], g: &[f64], x: &[f64], bounds: &[(f64, f64)]) -> Option<Vec<f64>> {
    let n = x.len();
    let mut held: Vec<Option<(f64, bool)>> = vec![None; n];
    let mut last = None;
    for _ in 0..3 * n + 3 {
        let mut a = damped.to_vec();
        let mut rhs = g.to_vec();
        for (p, h) in held.iter().enumerate() {
            let Some((d, _)) = *h else { continue };
            for q in (0..n).filter(|q| *q != p) {
                rhs[q] -= a[q][p] * d;
                a[q][p] = 0.0;
                a[p][q] = 0.0;
            }
            a[p][p] = 1.0;
            rhs[p] = d;
        }
        let d = linalg::solve(&a, &rhs)?;
        let mut changed = false;
        for p in 0..n {
            if held[p].is_some() {
                continue;
            }
            let (lo, hi) = bounds[p];
            if x[p] + d[p] < lo {
                held[p] = Some((lo - x[p], true));
                changed = true;
            } else if x[p] + d[p] > hi {
                held[p] = Some((hi - x[p], false));
                changed = true;
            }
        }
        if !changed {
            for p in 0..n {
                let Some((_, lower)) = held[p] else { continue };
                let slope = (0..n).map(|q| damped[p][q] * d[q]).sum::<f64>() - g[p];
                if (lower && slope < 0.0) || (!lower && slope > 0.0) {
                    held[p] = None;
                    changed = true;
                }
            }
        }
        if !changed {
            return Some(d);
        }
        last = Some(d);
    }
    last
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeastSquares {
    pub converged: bool,
    pub iterations: usize,
    /// Largest absolute residual at the end.
    pub residual: f64,
}

/// Levenberg–Marquardt: moves `x` (kept within `bounds`) until every value of `f` is within `tol` of zero.
pub fn least_squares(f: &mut dyn FnMut(&[f64]) -> Option<Vec<f64>>, x: &mut Vec<f64>, bounds: &[(f64, f64)], tol: f64) -> LeastSquares {
    let n = x.len();
    let Some(mut r) = f(x) else { return LeastSquares { converged: false, iterations: 0, residual: f64::INFINITY } };
    let done = |r: &[f64], iterations| LeastSquares { converged: largest(r) <= tol, iterations, residual: largest(r) };
    if n == 0 {
        return done(&r, 0);
    }
    let (mut lambda, mut stalled) = (1e-3, 0usize);
    for it in 0..MAX_ITERATIONS {
        if largest(&r) <= tol {
            return done(&r, it);
        }
        let m = r.len();
        let Some(jac) = jacobian(f, x, m) else { return LeastSquares { converged: false, iterations: it, residual: largest(&r) } };
        let mut jtj = vec![vec![0.0; n]; n];
        let mut g = vec![0.0; n];
        for (i, ri) in r.iter().enumerate() {
            let row = &jac[i * n..(i + 1) * n];
            for (p, a) in row.iter().enumerate().filter(|(_, a)| **a != 0.0) {
                g[p] -= a * ri;
                for (q, b) in row.iter().enumerate().skip(p) {
                    jtj[p][q] += a * b;
                }
            }
        }
        for p in 0..n {
            for q in 0..p {
                jtj[p][q] = jtj[q][p];
            }
        }
        let mut stepped = false;
        while lambda < 1e12 {
            let mut damped = jtj.clone();
            for p in 0..n {
                damped[p][p] += lambda * (1.0 + jtj[p][p]);
            }
            if let Some(d) = bounded_step(&damped, &g, x, bounds) {
                let next: Vec<f64> = x.iter().zip(&d).zip(bounds).map(|((v, dv), (lo, hi))| (v + dv).max(*lo).min(*hi)).collect();
                if let Some(rn) = f(&next) {
                    if norm(&rn) < norm(&r) {
                        stalled = if norm(&rn) > STALLED * norm(&r) { stalled + 1 } else { 0 };
                        *x = next;
                        r = rn;
                        lambda = (lambda / 3.0).max(1e-9);
                        stepped = true;
                        break;
                    }
                }
            }
            lambda *= 4.0;
        }
        if !stepped || (stalled >= MAX_STALLED && largest(&r) > tol) {
            return done(&r, it + 1);
        }
    }
    done(&r, MAX_ITERATIONS)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solves_and_respects_bounds() {
        let mut x = vec![0.5, 0.5];
        let r = least_squares(
            &mut |v: &[f64]| Some(vec![v[0] * v[0] + v[1] * v[1] - 1.0, v[0] - v[1]]),
            &mut x,
            &[(f64::NEG_INFINITY, f64::INFINITY); 2],
            1e-12,
        );
        assert!(r.converged);
        assert!((x[0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-10);
        let mut y = vec![0.0];
        let r = least_squares(&mut |v: &[f64]| Some(vec![v[0] - 2.0]), &mut y, &[(-1.0, 1.0)], 1e-9);
        assert!(!r.converged);
        assert_eq!(y[0], 1.0);
    }

    #[test]
    fn bounded_step_holds_and_releases() {
        let released = bounded_step(&[vec![13.5, 12.0], vec![12.0, 13.5]], &[-4.0, 0.0], &[0.0, 0.0], &[(-1.0, 1.0); 2]).unwrap();
        assert_eq!(released[0], -1.0);
        assert!((released[1] - 8.0 / 9.0).abs() < 1e-12);
        let cycling = bounded_step(
            &[vec![18.5, 12.0, 18.0], vec![12.0, 8.5, 12.0], vec![18.0, 12.0, 19.5]],
            &[4.0, 0.0, -4.0],
            &[0.0; 3],
            &[(-1.0, 1.0); 3],
        );
        assert_eq!(cycling, Some(vec![1.0, 1.0, -1.0]));
    }
}
