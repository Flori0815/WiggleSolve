import { buildSystem } from '../../definition/build';
import type { MechanismDefinition } from '../../definition/schema';
import { axisVector } from '../../math/axis';
import { conditionPairs } from '../conditions';
import type { Instruction } from '../Executor';
import { jacobian, largest, leastSquares } from './leastSquares';
import { rank, solveLinear } from '../../math/linalg';
import { identity, invertRigid, mul, normalize, position, rotation, translation } from './mat';
import type { M4, V3 } from './mat';

/**
 * Independent reference solver in the style of SolidCraft's assembly joint
 * solver (crates/doc/src/joints.rs, MIT; see leastSquares.ts):
 *
 * 1. The mechanism is read as a joint graph. Every joint use (actuator,
 *    actuator output, solver step) is one degree of freedom acting about its
 *    pivot frame on a set of bodies; uses moving the same bodies form one
 *    joint, and each joint hangs below the joint whose body set is the
 *    smallest strict superset of its own — a spanning tree out from the
 *    fixed bodies.
 * 2. Bodies are placed along the tree for given values (forward kinematics,
 *    in double precision).
 * 3. The node pairs of the definition's loop conditions are the closures.
 *    Closures that share no free value are solved as separate groups, each by
 *    bounded Levenberg–Marquardt over all its free values at once.
 *
 * It uses none of WiggleSolve's solving sequence (step order, damping, CCD),
 * only the geometry, the joints and what has to meet — so comparing both
 * solutions checks the sequence.
 */

interface Dof {
  /** `act:<id>` for driven values, `joint:<id>` for free ones. */
  key: string;
  type: 'revolute' | 'prismatic';
  axis: V3;
  /** Pivot frame in world coordinates in the reference pose. */
  pivot: M4;
  pivotInv: M4;
  ratio: number;
}

interface TreeJoint {
  bodies: string[];
  /** Bodies this joint places directly (not through a joint below it). */
  children: string[];
  /** Body the joint is mounted on, or null for the world. */
  parent: string | null;
  dofs: Dof[];
}

interface Group {
  vars: string[];
  pairs: Array<[string, string]>;
}

export interface TreeSolveResult {
  converged: boolean;
  /** Levenberg–Marquardt iterations, summed over groups and continuation steps. */
  iterations: number;
  /** Largest closure gap (length units). */
  residual: number;
  /**
   * Remaining mobility of the closed loops at the solution (free values minus
   * the rank of the closure Jacobian). Above 0 the pose is not unique: other
   * solvers may find a different, equally valid one.
   */
  mobility: number;
  /**
   * How much a closure gap moves the nodes, at the solution of uniquely
   * determined groups: the largest row sum of |J_nodes (JᵀJ)⁻¹ Jᵀ|, with J the
   * closure Jacobian. Two solutions whose gaps are each within a tolerance t
   * differ by at most about 2 · t · amplification.
   */
  amplification: number;
  /** World transform of every body. */
  bodies: Map<string, M4>;
  /** World position of every node. */
  nodes: Map<string, V3>;
}

const setKey = (bodies: string[]) => [...bodies].sort().join('\u0000');

export class TreeSolver {
  private readonly joints: TreeJoint[];
  private readonly refBodies = new Map<string, M4>();
  private readonly refBodiesInv = new Map<string, M4>();
  /** Node → (body or null for global, position in the body frame / world). */
  private readonly nodes = new Map<string, { body: string | null; local: V3 }>();
  private readonly freeKeys: string[];
  private readonly bounds = new Map<string, [number, number]>();
  private readonly groups: Group[];
  private readonly tolerance: number;
  /** Current values: free values are warm-started from the last solve. */
  private values = new Map<string, number>();
  /** Values in the definition's pose; bodies are placed by the difference from these. */
  private readonly initial: Map<string, number>;

  /**
   * @param def mechanism in the pose to start from
   * @param initial joint (`joint:<id>`) and actuator (`act:<id>`) values in
   *   that pose, when it is not the zero pose (limits apply to the values)
   */
  constructor(def: MechanismDefinition, initial: Map<string, number> = new Map()) {
    this.initial = initial;
    const system = buildSystem(def);
    const f64 = (m: { elements: Float32Array }): M4 => Array.from(m.elements);
    system.bodies.forEach((b, id) => {
      this.refBodies.set(id, f64(b.transform));
      this.refBodiesInv.set(id, invertRigid(f64(b.transform)));
    });
    system.nodes.forEach((n, id) => {
      const body = system.findBodyOfNode(id)?.id ?? null;
      const world = position(f64(n.absoluteTransform));
      const local = body ? position(mul(this.refBodiesInv.get(body)!, translation(world))) : world;
      this.nodes.set(id, { body, local });
    });
    const pivotOf = (node: string): M4 | null => {
      const n = system.nodes.get(node);
      return n ? f64(n.absoluteTransform) : null;
    };

    // ── Joint uses → degrees of freedom, grouped by the bodies they move ──
    const bySet = new Map<string, { bodies: string[]; dofs: Dof[] }>();
    const addDof = (bodies: string[], dof: Omit<Dof, 'pivot' | 'pivotInv'>, pivotNode: string) => {
      const pivot = pivotOf(pivotNode);
      if (!pivot || bodies.length === 0) return;
      const key = setKey(bodies);
      const entry = bySet.get(key) ?? { bodies: [...bodies], dofs: [] };
      if (!entry.dofs.some(d => d.key === dof.key && d.ratio === dof.ratio && d.pivot.every((v, i) => v === pivot[i]))) {
        entry.dofs.push({ ...dof, pivot, pivotInv: invertRigid(pivot) });
      }
      bySet.set(key, entry);
    };
    for (const a of def.actuators) {
      const base = { key: `act:${a.id}`, type: a.type, axis: axisVector(a.axis) };
      addDof(a.movingBodies, { ...base, ratio: 1 }, a.pivotNode);
      for (const o of a.outputs ?? []) addDof(o.movingBodies, { ...base, ratio: o.ratio ?? 1 }, o.pivotNode);
    }
    const jointDefs = new Map(def.system.joints.map(j => [j.id, j]));
    const solverUse = (jointId: string, pivotNode: string, bodies: string[]) => {
      const j = jointDefs.get(jointId);
      if (!j) return;
      this.bounds.set(`joint:${jointId}`, [...j.limits]);
      addDof(bodies, { key: `joint:${jointId}`, type: j.type, axis: normalize([...j.axis]), ratio: 1 }, pivotNode);
    };
    const visit = (list: Instruction[]) => list.forEach(i => {
      if (i.type === 'loop') return visit(i.steps);
      const op = i.operation;
      if (op.type === 'align_node') solverUse(op.jointId, op.pivotNode, op.movingBodies);
      else op.joints.forEach(j => solverUse(j.jointId, j.pivotNode, j.movingBodies));
    });
    const sequence = def.sequence as Instruction[];
    visit(sequence);

    // ── Spanning tree: each joint below the smallest strict superset ──────
    const entries = [...bySet.values()].sort((a, b) => b.bodies.length - a.bodies.length);
    const superset = (e: { bodies: string[] }) => entries
      .filter(o => o !== e && o.bodies.length > e.bodies.length && e.bodies.every(b => o.bodies.includes(b)))
      .sort((a, b) => a.bodies.length - b.bodies.length)[0];
    const joints = entries.map(e => ({ ...e, parentEntry: superset(e), children: [] as string[], parent: null as string | null }));
    for (const j of joints) {
      const below = joints.filter(o => o.parentEntry === bySet.get(setKey(j.bodies)));
      const placedBelow = new Set(below.flatMap(o => o.bodies));
      j.children = j.bodies.filter(b => !placedBelow.has(b));
    }
    for (const j of joints) {
      if (!j.parentEntry) continue;
      const above = joints.find(o => setKey(o.bodies) === setKey(j.parentEntry!.bodies))!;
      // Mounted on the body above that carries the pivot, else the first one it places directly.
      const pivotBody = this.nodeBodyAt(j.dofs[0].pivot, above.children);
      j.parent = pivotBody ?? above.children[0] ?? null;
    }
    this.joints = joints.map(({ bodies, children, parent, dofs }) => ({ bodies, children, parent, dofs }));

    // ── Closures and their independent groups ─────────────────────────────
    const pairs: Array<[string, string]> = [];
    const thresholds: number[] = [];
    const collect = (list: Instruction[]) => list.forEach(i => {
      if (i.type !== 'loop') return;
      thresholds.push(i.condition.threshold);
      conditionPairs(i.condition).forEach(p => {
        if (this.nodes.has(p[0]) && this.nodes.has(p[1]) && !pairs.some(q => q[0] === p[0] && q[1] === p[1])) pairs.push(p);
      });
      collect(i.steps);
    });
    collect(sequence);
    this.tolerance = thresholds.length ? Math.min(...thresholds) / 2 : 1e-6;
    this.freeKeys = [...new Set(this.joints.flatMap(j => j.dofs.map(d => d.key)).filter(k => k.startsWith('joint:')))];
    this.freeKeys.forEach(k => this.values.set(k, initial.get(k) ?? 0));
    initial.forEach((v, k) => { if (k.startsWith('act:')) this.values.set(k, v); });
    this.groups = this.groupClosures(pairs);
  }

  /** Body (among `candidates`) that carries a node at the given frame's origin. */
  private nodeBodyAt(frame: M4, candidates: string[]): string | null {
    const p = position(frame);
    for (const [, n] of this.nodes) {
      if (!n.body || !candidates.includes(n.body)) continue;
      const w = position(mul(this.refBodies.get(n.body)!, translation(n.local)));
      if (Math.hypot(w[0] - p[0], w[1] - p[1], w[2] - p[2]) < 1e-6) return n.body;
    }
    return null;
  }

  /** Closures sharing a free value are solved together (SolidCraft's loop groups). */
  private groupClosures(pairs: Array<[string, string]>): Group[] {
    const movers = (key: string) => new Set(this.joints.filter(j => j.dofs.some(d => d.key === key)).flatMap(j => j.bodies));
    const varsOf = (pair: [string, string]) => this.freeKeys.filter(k => {
      const moved = movers(k);
      return pair.some(n => {
        const body = this.nodes.get(n)!.body;
        return body !== null && moved.has(body);
      });
    });
    const groups: Group[] = [];
    for (const pair of pairs) {
      let group: Group = { vars: varsOf(pair), pairs: [pair] };
      for (const other of groups.filter(g => g.vars.some(v => group.vars.includes(v)))) {
        group = { vars: [...new Set([...group.vars, ...other.vars])], pairs: [...other.pairs, ...group.pairs] };
        groups.splice(groups.indexOf(other), 1);
      }
      groups.push(group);
    }
    return groups;
  }

  /** Largest row sum of |J_nodes (JᵀJ)⁻¹ Jᵀ| for a group at `x` (see `amplification`). */
  private gapAmplification(g: Group, x: number[], closure: number[][]): number {
    const n = x.length;
    const nodeIds = [...this.nodes.keys()];
    const nodesAt = (xs: number[]) => {
      const values = new Map(this.values);
      g.vars.forEach((v, i) => values.set(v, xs[i]));
      const pos = this.nodePositions(this.place(values));
      return nodeIds.flatMap(id => pos.get(id)!);
    };
    const jn = jacobian(nodesAt, x, nodeIds.length * 3)!;
    const jtj = Array.from({ length: n }, (_, a) => Array.from({ length: n }, (_, b) => closure.reduce((s, row) => s + row[a] * row[b], 0)));
    // Columns of (JᵀJ)⁻¹ Jᵀ: one solve per closure row.
    const pinv = closure.map(row => solveLinear(jtj.map(r => [...r]), row)!);
    let worst = 0;
    for (let i = 0; i < nodeIds.length * 3; i++) {
      let sum = 0;
      for (const col of pinv) sum += Math.abs(col.reduce((acc, v, k) => acc + jn[i * n + k] * v, 0));
      worst = Math.max(worst, sum);
    }
    return worst;
  }

  /** World transform of every body for the given values (forward kinematics along the tree). */
  place(values: Map<string, number>): Map<string, M4> {
    const placed = new Map<string, M4>();
    for (const [id, m] of this.refBodies) placed.set(id, m);
    for (const j of this.joints) {
      let motion = identity();
      for (const d of j.dofs) {
        const s = ((values.get(d.key) ?? 0) - (this.initial.get(d.key) ?? 0)) * d.ratio;
        const local = d.type === 'revolute' ? rotation(d.axis, s) : translation([d.axis[0] * s, d.axis[1] * s, d.axis[2] * s]);
        motion = mul(motion, mul(d.pivot, mul(local, d.pivotInv)));
      }
      // Parent displacement from its reference pose, then this joint's motion.
      const carry = j.parent ? mul(placed.get(j.parent)!, this.refBodiesInv.get(j.parent)!) : identity();
      const delta = mul(carry, motion);
      for (const b of j.children) placed.set(b, mul(delta, this.refBodies.get(b)!));
    }
    return placed;
  }

  private nodePositions(bodies: Map<string, M4>): Map<string, V3> {
    const out = new Map<string, V3>();
    for (const [id, n] of this.nodes) {
      out.set(id, n.body ? position(mul(bodies.get(n.body)!, translation(n.local))) : n.local);
    }
    return out;
  }

  private gaps(values: Map<string, number>, pairs: Array<[string, string]>): number[] {
    const nodes = this.nodePositions(this.place(values));
    return pairs.flatMap(([a, b]) => {
      const pa = nodes.get(a)!;
      const pb = nodes.get(b)!;
      return [pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]];
    });
  }

  /**
   * Solves for the given actuator values (id → value). Moves from the previous
   * driven values in steps of at most `maxStep` (fraction of each actuator's
   * travel) so the closures stay on their branch, as WiggleSolve does.
   */
  solve(actuators: Map<string, number>, travel: Map<string, number> = new Map(), maxStep = 0.05): TreeSolveResult {
    const target = new Map([...actuators].map(([id, v]) => [`act:${id}`, v]));
    let steps = 1;
    for (const [key, to] of target) {
      const span = travel.get(key.slice(4)) ?? 0;
      if (span > 0) steps = Math.max(steps, Math.ceil(Math.abs(to - (this.values.get(key) ?? 0)) / (span * maxStep)));
    }
    const from = new Map(this.values);
    let iterations = 0;
    let converged = true;
    let mobility = 0;
    let amplification = 0;
    for (let k = 1; k <= steps; k++) {
      for (const [key, to] of target) {
        const start = from.get(key) ?? 0;
        this.values.set(key, start + (to - start) * k / steps);
      }
      converged = true;
      mobility = 0;
      amplification = 0;
      for (const g of this.groups) {
        const x = g.vars.map(v => this.values.get(v) ?? 0);
        const bounds = g.vars.map(v => this.bounds.get(v) ?? [-Infinity, Infinity] as [number, number]);
        const gapsAt = (xs: number[]) => {
          const values = new Map(this.values);
          g.vars.forEach((v, i) => values.set(v, xs[i]));
          return this.gaps(values, g.pairs);
        };
        const result = leastSquares(gapsAt, x, bounds, this.tolerance);
        g.vars.forEach((v, i) => this.values.set(v, x[i]));
        iterations += result.iterations;
        converged &&= result.converged;
        if (k === steps) {
          const jac = jacobian(gapsAt, x, g.pairs.length * 3)!;
          const rows = Array.from({ length: g.pairs.length * 3 }, (_, i) => jac.slice(i * x.length, (i + 1) * x.length));
          const free = x.length - rank(rows, 1e-6);
          mobility += free;
          if (free === 0) amplification = Math.max(amplification, this.gapAmplification(g, x, rows));
        }
      }
    }
    const bodies = this.place(this.values);
    const pairs = this.groups.flatMap(g => g.pairs);
    return { converged, iterations, residual: largest(this.gaps(this.values, pairs)), mobility, amplification, bodies, nodes: this.nodePositions(bodies) };
  }
}
