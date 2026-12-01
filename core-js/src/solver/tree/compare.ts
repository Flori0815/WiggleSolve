import type { Mechanism, SolveResult } from '../../simulation/Mechanism';
import { TreeSolver } from './TreeSolver';
import type { TreeSolveResult } from './TreeSolver';

export interface BodyDeviation {
  body: string;
  /** Largest node position difference on this body (length units). */
  max: number;
}

/**
 * - `agree`: both converged to the same unique pose: apart by no more than the
 *   loop tolerances allow (`allowedDeviation`)
 * - `differ`: both converged, pose unique, but further apart than that
 * - `not-unique`: both converged, the loops keep mobility — several poses are valid
 * - `convergence`: only one of the solvers converged
 * - `both-failed`: neither converged
 */
export type ComparisonVerdict = 'agree' | 'differ' | 'not-unique' | 'convergence' | 'both-failed';

export interface SolverComparison {
  verdict: ComparisonVerdict;
  /** Largest loop tolerance of the mechanism (length units). */
  tolerance: number;
  /**
   * How far two correct solutions may be apart: twice the tolerance, amplified
   * through the linkage (TreeSolveResult.amplification), at least 0.1 mm for
   * single-precision rounding.
   */
  allowedDeviation: number;
  wiggle: SolveResult;
  tree: Omit<TreeSolveResult, 'bodies' | 'nodes'>;
  /** Largest node position difference between both solutions. */
  maxDeviation: number;
  /** Root mean square of all node position differences. */
  rmsDeviation: number;
  /** Bodies sorted by deviation, largest first. */
  bodies: BodyDeviation[];
  /** The reference solution, for display. */
  solution: TreeSolveResult;
}

/**
 * Runs the independent tree solver alongside a mechanism and compares the
 * node positions of both solutions. Create it when the simulation starts
 * (reference pose) and call `update` after every drive.
 */
export class SolverComparator {
  private readonly mechanism: Mechanism;
  private readonly solver: TreeSolver;
  private readonly tolerance: number;

  constructor(mechanism: Mechanism) {
    this.mechanism = mechanism;
    const initial = new Map<string, number>();
    mechanism.system.joints.forEach((j, id) => initial.set(`joint:${id}`, j.value));
    mechanism.actuators.forEach(a => initial.set(`act:${a.id}`, mechanism.getActuatorValue(a.id)));
    const def = mechanism.toDefinition();
    this.solver = new TreeSolver(def, initial);
    this.tolerance = Math.max(0, ...def.sequence.map(l => l.condition.threshold));
  }

  update(wiggle: SolveResult): SolverComparison {
    const m = this.mechanism;
    const values = new Map(m.actuators.map(a => [a.id, m.getActuatorValue(a.id)]));
    const travel = new Map(m.actuators.map(a => {
      const [lo, hi] = m.getActuatorLimits(a.id);
      return [a.id, hi - lo];
    }));
    const solution = this.solver.solve(values, travel);

    const perBody = new Map<string, number>();
    let sumSq = 0;
    let count = 0;
    let max = 0;
    for (const [id, node] of m.system.nodes) {
      const ref = solution.nodes.get(id);
      if (!ref) continue;
      const [x, y, z] = node.absoluteTransform.getTranslation();
      const d = Math.hypot(x - ref[0], y - ref[1], z - ref[2]);
      sumSq += d * d;
      count++;
      max = Math.max(max, d);
      const body = m.system.findBodyOfNode(id)?.id;
      if (body) perBody.set(body, Math.max(perBody.get(body) ?? 0, d));
    }
    const { converged, iterations, residual, mobility, amplification } = solution;
    const allowedDeviation = Math.max(1e-4, 2 * this.tolerance * Math.max(1, amplification));
    let verdict: ComparisonVerdict;
    if (wiggle.converged !== converged) verdict = 'convergence';
    else if (!converged) verdict = 'both-failed';
    else if (mobility > 0) verdict = 'not-unique';
    else verdict = max <= allowedDeviation ? 'agree' : 'differ';
    return {
      verdict,
      tolerance: this.tolerance,
      allowedDeviation,
      wiggle,
      tree: { converged, iterations, residual, mobility, amplification },
      maxDeviation: max,
      rmsDeviation: count ? Math.sqrt(sumSq / count) : 0,
      bodies: [...perBody].map(([body, d]) => ({ body, max: d })).sort((a, b) => b.max - a.max),
      solution,
    };
  }
}
