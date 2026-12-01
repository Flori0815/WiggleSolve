import { buildSequence, buildSystem, copyActuator, parseDefinition } from '../definition/build';
import { axisVector } from '../math/axis';
import { serializeDefinition } from '../definition/serialize';
import type { ActuatorDef, MechanismDefinition, PoseDef } from '../definition/schema';
import { Joint } from '../elements/Joint';
import { Executor } from '../solver/Executor';
import { operationJointIds } from '../solver/operations';
import type { Instruction } from '../solver/Executor';
import { KinematicSystem } from '../system/KinematicSystem';
import { captureSnapshot, restoreSnapshot } from '../system/snapshot';
import type { SystemSnapshot } from '../system/snapshot';
import { applyJointDelta } from '../system/utils';

/** Outcome of running the solving sequence. */
export interface SolveResult {
  converged: boolean;
  /** Set when the sequence could not run (e.g. it references a missing node). */
  error?: string;
  /** When not converged: solver joints that ended at one of their limits (likely cause). */
  jointsAtLimit?: string[];
}

export type ElementKind = 'node' | 'body' | 'actuator';

/** Where a joint acts: its axis (in the pivot node's frame) at a pivot node. */
export interface JointFrame {
  jointId: string;
  type: 'revolute' | 'prismatic';
  /** Unit direction in the pivot node's frame. */
  axis: [number, number, number];
  pivotNode: string;
  /** `actuator` for manual drives, `solver` for joints moved by the sequence. */
  role: 'actuator' | 'solver';
}

type LoopInstruction = Extract<Instruction, { type: 'loop' }>;

/** Slider range used when an actuator has no (finite) joint limits. */
export const DEFAULT_DRIVE_RANGE = {
  revolute: [-Math.PI, Math.PI] as [number, number],
  prismatic: [-1, 1] as [number, number],
};

/**
 * A complete, runnable mechanism: the kinematic system plus its actuators
 * (manual drives) and solving sequence.
 *
 * Lifecycle: edit the definition freely, call {@link startSimulation} to
 * freeze it, then {@link drive} actuators; {@link stopSimulation} returns to
 * the exact definition pose.
 */
export class Mechanism {
  readonly system: KinematicSystem;
  name = 'Untitled';
  description = '';
  actuators: ActuatorDef[] = [];
  sequence: Instruction[] = [];
  /** Saved poses (actuator values), kept with the definition. */
  poses: PoseDef[] = [];

  private driveValues = new Map<string, number>();
  private definitionSnapshot: SystemSnapshot | null = null;

  constructor(system = new KinematicSystem()) {
    this.system = system;
  }

  /** Validates raw JSON and builds a new mechanism from it. */
  static fromDefinition(input: unknown): Mechanism {
    const mechanism = new Mechanism();
    mechanism.load(parseDefinition(input));
    return mechanism;
  }

  /** Replaces the whole mechanism in place with a validated definition. */
  load(def: MechanismDefinition): void {
    buildSystem(def, this.system);
    this.name = def.name;
    this.description = def.description;
    this.actuators = def.actuators.map(copyActuator);
    this.sequence = buildSequence(def.sequence);
    this.poses = (def.poses ?? []).map(p => ({ name: p.name, values: { ...p.values } }));
    this.driveValues.clear();
    this.definitionSnapshot = null;
  }

  toDefinition(): MechanismDefinition {
    const def = serializeDefinition(this, this.system, this.actuators, this.sequence);
    return this.poses.length ? { ...def, poses: this.poses.map(p => ({ name: p.name, values: { ...p.values } })) } : def;
  }

  // ── Actuators ──────────────────────────────────────────────────────────────

  getActuator(id: string): ActuatorDef | undefined {
    return this.actuators.find(a => a.id === id);
  }

  /** Drive range: the limits of the joint sharing the actuator's id, if finite. */
  getActuatorLimits(id: string): [number, number] {
    const actuator = this.getActuator(id);
    const fallback = DEFAULT_DRIVE_RANGE[actuator?.type ?? 'revolute'];
    const limits = this.system.joints.get(id)?.limits;
    if (!limits) return [...fallback];
    return [
      Number.isFinite(limits[0]) ? limits[0] : fallback[0],
      Number.isFinite(limits[1]) ? limits[1] : fallback[1],
    ];
  }

  /**
   * Sets the drive range of an actuator by writing the limits of the joint that
   * shares its id (creating that joint if needed).
   */
  setActuatorLimits(id: string, limits: [number, number]): void {
    const actuator = this.getActuator(id);
    if (!actuator) throw new Error(`Unknown actuator "${id}"`);
    const ordered: [number, number] = [Math.min(...limits), Math.max(...limits)];
    const joint = this.system.joints.get(id);
    if (joint) joint.limits = ordered;
    else this.system.addJoint(new Joint(id, actuator.type, axisVector(actuator.axis), 0, ordered));
  }

  getActuatorValue(id: string): number {
    return this.driveValues.get(id) ?? 0;
  }

  /**
   * Moves an actuator to an absolute value (clamped to its limits) by rigidly
   * transforming its moving bodies about its pivot, and every additional output
   * about its own pivot (scaled by its ratio). Returns the applied value.
   */
  setActuatorValue(id: string, value: number): number {
    const actuator = this.getActuator(id);
    if (!actuator) throw new Error(`Unknown actuator "${id}"`);
    const pivot = this.system.nodes.get(actuator.pivotNode);
    const [lo, hi] = this.getActuatorLimits(id);
    const target = Math.max(lo, Math.min(hi, value));
    if (!pivot) return this.getActuatorValue(id);

    const driveJoint = new Joint(id, actuator.type, axisVector(actuator.axis));
    const delta = target - this.getActuatorValue(id);
    const bodiesOf = (ids: string[]) => ids.map(bodyId => this.system.bodies.get(bodyId)).filter(b => b !== undefined);
    applyJointDelta(driveJoint, pivot, bodiesOf(actuator.movingBodies), delta);
    for (const output of actuator.outputs ?? []) {
      const outputPivot = this.system.nodes.get(output.pivotNode);
      if (outputPivot) applyJointDelta(driveJoint, outputPivot, bodiesOf(output.movingBodies), delta * (output.ratio ?? 1));
    }
    this.driveValues.set(id, target);
    return target;
  }

  /**
   * Every joint with the pivot it acts about, collected from the actuators
   * (incl. their outputs) and the solving sequence. A joint used at several
   * pivots appears once per pivot.
   */
  jointFrames(): JointFrame[] {
    const frames = new Map<string, JointFrame>();
    const add = (f: JointFrame) => {
      const key = `${f.jointId}@${f.pivotNode}`;
      if (!frames.has(key) && this.system.nodes.has(f.pivotNode)) frames.set(key, f);
    };
    for (const a of this.actuators) {
      for (const pivotNode of [a.pivotNode, ...(a.outputs ?? []).map(o => o.pivotNode)]) {
        add({ jointId: a.id, type: a.type, axis: axisVector(a.axis), pivotNode, role: 'actuator' });
      }
    }
    const fromSolver = (jointId: string, pivotNode: string) => {
      const joint = this.system.joints.get(jointId);
      if (!joint || joint.type === 'fixed') return;
      const len = Math.hypot(...joint.axis) || 1;
      add({ jointId, type: joint.type, axis: joint.axis.map(v => v / len) as [number, number, number], pivotNode, role: 'solver' });
    };
    const visit = (list: Instruction[]) => list.forEach(i => {
      if (i.type === 'loop') return visit(i.steps);
      const op = i.operation;
      if (op.type === 'align_node') fromSolver(op.jointId, op.pivotNode);
      else op.joints.forEach(j => fromSolver(j.jointId, j.pivotNode));
    });
    visit(this.sequence);
    return [...frames.values()];
  }

  /** Runs the solving sequence. Never throws: errors are reported in the result. */
  solve(): SolveResult {
    try {
      if (new Executor(this.system).execute(this.sequence)) return { converged: true };
      return { converged: false, jointsAtLimit: this.solverJointsAtLimit() };
    } catch (e) {
      return { converged: false, error: e instanceof Error ? e.message : String(e) };
    }
  }

  private solverJointsAtLimit(): string[] {
    const ids = new Set<string>();
    const collect = (list: Instruction[]) => list.forEach(i => {
      if (i.type === 'loop') collect(i.steps); else operationJointIds(i.operation).forEach(id => ids.add(id));
    });
    collect(this.sequence);
    return [...ids].filter(id => {
      const joint = this.system.joints.get(id);
      return joint !== undefined && joint.limits.some(limit => Math.abs(joint.value - limit) < 1e-9);
    });
  }

  // ── Drive groups ─────────────────────────────────────────────────────────

  /** Actuator groups in order of first appearance, with their member ids. */
  actuatorGroups(): Array<{ group: string; actuators: string[] }> {
    const groups = new Map<string, string[]>();
    for (const a of this.actuators) {
      if (a.group) groups.set(a.group, [...(groups.get(a.group) ?? []), a.id]);
    }
    return [...groups].map(([group, actuators]) => ({ group, actuators }));
  }

  private groupMembers(group: string): ActuatorDef[] {
    return this.actuators.filter(a => a.group === group);
  }

  /** Mean position of a group's actuators as a fraction (0–1) of their travel. */
  getGroupFraction(group: string): number {
    const members = this.groupMembers(group);
    if (members.length === 0) return 0;
    const fractions = members.map(a => {
      const [lo, hi] = this.getActuatorLimits(a.id);
      return hi > lo ? (this.getActuatorValue(a.id) - lo) / (hi - lo) : 0;
    });
    return fractions.reduce((sum, f) => sum + f, 0) / fractions.length;
  }

  /**
   * Moves every actuator of a group to `fraction` (0–1) of its own travel and
   * solves once.
   */
  driveGroup(group: string, fraction: number): SolveResult {
    const f = Math.max(0, Math.min(1, fraction));
    const targets = new Map(this.groupMembers(group).map(a => {
      const [lo, hi] = this.getActuatorLimits(a.id);
      return [a.id, lo + f * (hi - lo)];
    }));
    return this.driveTo(targets);
  }

  // ── Poses ──────────────────────────────────────────────────────────────────

  /** Name of the built-in pose with every actuator at 0 (the reference pose). */
  static readonly NEUTRAL_POSE = 'Neutral';

  /** Actuator values of a pose; actuators it does not list (or the neutral pose) are at 0. */
  poseValues(name: string): Map<string, number> {
    const pose = this.poses.find(p => p.name === name);
    return new Map(this.actuators.map(a => [a.id, pose?.values[a.id] ?? 0]));
  }

  /**
   * Saves the current actuator values as a pose (replacing one of the same
   * name). Without a name, the next free "Pose n" is used.
   */
  capturePose(name?: string): PoseDef {
    let n = this.poses.length + 1;
    while (!name && this.poses.some(p => p.name === `Pose ${n}`)) n++;
    const pose: PoseDef = {
      name: name ?? `Pose ${n}`,
      values: Object.fromEntries(this.actuators.map(a => [a.id, this.getActuatorValue(a.id)])),
    };
    const at = this.poses.findIndex(p => p.name === pose.name);
    if (at >= 0) this.poses[at] = pose; else this.poses.push(pose);
    return pose;
  }

  renamePose(from: string, to: string): boolean {
    const pose = this.poses.find(p => p.name === from);
    if (!pose || !to.trim() || to === Mechanism.NEUTRAL_POSE || this.poses.some(p => p.name === to)) return false;
    pose.name = to;
    return true;
  }

  removePose(name: string): void {
    this.poses = this.poses.filter(p => p.name !== name);
  }

  /**
   * Drives every actuator to `from + t · (to − from)` between two poses
   * (t from 0 to 1) and solves — one control for many actuators.
   */
  blendPoses(from: string, to: string, t: number): SolveResult {
    const a = this.poseValues(from);
    const b = this.poseValues(to);
    const f = Math.max(0, Math.min(1, t));
    return this.driveTo(new Map([...b].map(([id, v]) => [id, a.get(id)! + f * (v - a.get(id)!)])));
  }

  /** Sets an actuator and re-solves the dependent constraints. */
  drive(id: string, value: number): SolveResult {
    return this.driveTo(new Map([[id, value]]));
  }

  /**
   * Largest actuator move (fraction of its travel) solved in one go. Larger
   * moves are followed in steps, as a real drive would, so closed loops stay
   * on their assembly branch.
   */
  static readonly MAX_STEP_FRACTION = 0.05;

  private driveTo(targets: Map<string, number>): SolveResult {
    let steps = 1;
    const plan = [...targets].map(([id, target]) => {
      const [lo, hi] = this.getActuatorLimits(id);
      const from = this.getActuatorValue(id);
      const to = Math.max(lo, Math.min(hi, target));
      if (hi > lo) steps = Math.max(steps, Math.ceil(Math.abs(to - from) / ((hi - lo) * Mechanism.MAX_STEP_FRACTION)));
      return { id, from, to };
    });
    let result: SolveResult = { converged: true };
    for (let k = 1; k <= steps; k++) {
      for (const { id, from, to } of plan) this.setActuatorValue(id, from + (to - from) * k / steps);
      result = this.solve();
      if (result.error) return result;
    }
    return result;
  }

  // ── Definition ↔ simulation ──────────────────────────────────────────────

  get isSimulating(): boolean {
    return this.definitionSnapshot !== null;
  }

  /** Freezes the current definition pose so it can be restored later. */
  startSimulation(): SolveResult {
    this.definitionSnapshot = captureSnapshot(this.system);
    this.driveValues.clear();
    return this.solve();
  }

  /** Returns to the pose captured by {@link startSimulation}. */
  stopSimulation(): void {
    if (this.definitionSnapshot) restoreSnapshot(this.system, this.definitionSnapshot);
    this.definitionSnapshot = null;
    this.driveValues.clear();
  }

  // ── Editing ────────────────────────────────────────────────────────────────

  /** Returns why `id` cannot name a new element of `kind`, or null if it can. */
  validateNewId(kind: ElementKind, id: string): string | null {
    const trimmed = id.trim();
    if (!trimmed) return 'ID cannot be empty';
    if (trimmed !== id) return 'ID cannot start or end with whitespace';
    const taken =
      kind === 'node' ? this.system.nodes.has(id)
      : kind === 'body' ? this.system.bodies.has(id)
      : this.getActuator(id) !== undefined;
    return taken ? `${kind[0].toUpperCase()}${kind.slice(1)} '${id}' already exists` : null;
  }

  addActuator(id: string): ActuatorDef {
    const actuator: ActuatorDef = { id, type: 'revolute', axis: 'z', pivotNode: '', movingBodies: [] };
    this.actuators.push(actuator);
    return actuator;
  }

  removeActuator(id: string): void {
    this.actuators = this.actuators.filter(a => a.id !== id);
    this.driveValues.delete(id);
  }

  /** Appends an empty convergence loop to the sequence. */
  addLoop(): LoopInstruction {
    const loop: LoopInstruction = {
      type: 'loop',
      max_iterations: 100,
      condition: { type: 'distance_less_than', nodeA: '', nodeB: '', threshold: 0.01 },
      steps: [],
    };
    this.sequence.push(loop);
    return loop;
  }

  /** Appends an align step to a loop, backed by a new revolute joint. */
  addAlignStep(loop: LoopInstruction): Joint {
    let n = this.system.joints.size + 1;
    while (this.system.joints.has(`joint_${n}`)) n++;
    const joint = new Joint(`joint_${n}`, 'revolute', [0, 0, 1], 0, [...DEFAULT_DRIVE_RANGE.revolute]);
    this.system.addJoint(joint);
    loop.steps.push({
      type: 'operation',
      operation: { type: 'align_node', effectorNode: '', targetNode: '', pivotNode: '', jointId: joint.id, movingBodies: [] },
    });
    return joint;
  }

  /** Re-applies LookAt alignments (definition phase) and forward kinematics. */
  refresh(): void {
    if (!this.isSimulating) {
      for (const id of this.system.nodes.keys()) this.system.solveNodeAlignment(id);
    }
    this.system.updateForwardKinematics();
  }
}
