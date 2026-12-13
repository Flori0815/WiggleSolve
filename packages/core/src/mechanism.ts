import { parseCoreError, wasm } from './backend.js';
import type { WasmComparatorHandle, WasmMechanismHandle } from './backend.js';
import { axisVector, IDENTITY_MAT16 } from './matrix.js';
import type {
  ActuatorDef, BodyDef, GlobalNodeDef, JointFrame, JointType, LoopDef, Mat16, MechanismDefinition, MeshVisual,
  NodeDef, PoseDef, SolveResult, SolverComparison, Vec3,
} from './types.js';

/** Thrown for invalid definitions; `issues` are `[path] message` lines. */
export class DefinitionError extends Error {
  readonly issues: string[];
  constructor(issues: string[]) {
    super(`Invalid mechanism definition:\n  ${issues.join('\n  ')}`);
    this.name = 'DefinitionError';
    this.issues = issues;
  }
}

function call<T>(f: () => T): T {
  try {
    return f();
  } catch (e) {
    const err = parseCoreError(e);
    throw err.kind === 'definition' || err.kind === 'parameters' ? new DefinitionError(err.issues) : new Error(err.message);
  }
}

const result = (json: string): SolveResult => JSON.parse(json) as SolveResult;

export interface BodyView {
  id: string;
  /** World transform in the current pose. */
  transform: Mat16;
  nodes: string[];
  visuals: MeshVisual[];
}

export interface NodeView {
  id: string;
  /** Owning body, or null for a fixed (global) node. */
  body: string | null;
  /** Frame in the body (global nodes: world). */
  local: Mat16;
  /** World frame in the current pose. */
  absolute: Mat16;
  anchor: boolean;
}

export interface JointView {
  id: string;
  type: JointType;
  axis: Vec3;
  value: number;
  limits: [number, number];
}

/** Read-only snapshot of the system for rendering. */
export interface SystemView {
  bodies: Map<string, BodyView>;
  nodes: Map<string, NodeView>;
  joints: Map<string, JointView>;
}

export type ElementKind = 'node' | 'body' | 'actuator';

interface Structure {
  bodyIds: string[];
  nodes: Array<{ id: string; body: string | null; anchor: boolean; local: Mat16 }>;
  joints: Array<{ id: string; type: JointType; axis: Vec3; limits: [number, number] }>;
}

/**
 * A mechanism backed by the Rust core.
 *
 * `definition` is the editable source of truth while not simulating: edit it
 * (directly or with the helpers below) and call `refresh()` to rebuild. While
 * simulating, drive the actuators; `stopSimulation()` returns to the
 * definition pose.
 */
export class Mechanism {
  static readonly NEUTRAL_POSE = 'Neutral';

  definition: MechanismDefinition;
  private handle: WasmMechanismHandle;
  private structure!: Structure;
  private view: SystemView | null = null;

  private constructor(handle: WasmMechanismHandle) {
    this.handle = handle;
    this.definition = JSON.parse(handle.toJson()) as MechanismDefinition;
    this.readStructure();
  }

  /** Validates and builds a mechanism (object or JSON text); throws {@link DefinitionError}. */
  static fromDefinition(input: unknown): Mechanism {
    const text = typeof input === 'string' ? input : JSON.stringify(input);
    return new Mechanism(call(() => wasm().WasmMechanism.fromJson(text)));
  }

  /** Releases the WebAssembly memory of this mechanism. */
  free(): void {
    this.handle.free();
  }

  /** @internal */
  get wasmHandle(): WasmMechanismHandle {
    return this.handle;
  }

  get name(): string { return this.definition.name; }
  get description(): string { return this.definition.description; }
  get actuators(): ActuatorDef[] { return this.definition.actuators; }
  get sequence(): LoopDef[] { return this.definition.sequence; }
  get poses(): PoseDef[] { return this.definition.poses ?? []; }

  /**
   * Rebuilds the core from `definition` after edits. Returns the validation
   * issues; when there are any, the previous build stays active.
   */
  refresh(): string[] {
    if (this.isSimulating) return [];
    try {
      const next = call(() => wasm().WasmMechanism.fromJson(JSON.stringify(this.definition)));
      this.handle.free();
      this.handle = next;
      this.readStructure();
      return [];
    } catch (e) {
      return e instanceof DefinitionError ? e.issues : [String(e)];
    }
  }

  /** Definition with explicit body placements (as exported). */
  toDefinition(): MechanismDefinition {
    return JSON.parse(this.handle.toJson()) as MechanismDefinition;
  }

  private readStructure(): void {
    const s = JSON.parse(this.handle.structureJson()) as Omit<Structure, 'bodyIds'>;
    this.structure = { bodyIds: this.handle.bodyIds(), ...s };
    this.view = null;
  }

  private changed<T>(value: T): T {
    this.view = null;
    return value;
  }

  /** Bodies, nodes and joints in the current pose. */
  get system(): SystemView {
    if (this.view) return this.view;
    const bodyT = this.handle.bodyTransforms();
    const nodeT = this.handle.nodeTransforms();
    const values = this.handle.jointValues();
    const visuals = new Map(this.definition.system.bodies.map(b => [b.id, b.visuals ?? []]));
    const bodies = new Map<string, BodyView>();
    this.structure.bodyIds.forEach((id, i) => {
      bodies.set(id, { id, transform: Array.from(bodyT.subarray(16 * i, 16 * i + 16)), nodes: [], visuals: visuals.get(id) ?? [] });
    });
    const nodes = new Map<string, NodeView>();
    this.structure.nodes.forEach((n, i) => {
      nodes.set(n.id, { ...n, absolute: Array.from(nodeT.subarray(16 * i, 16 * i + 16)) });
      if (n.body) bodies.get(n.body)?.nodes.push(n.id);
    });
    const joints = new Map<string, JointView>();
    this.structure.joints.forEach((j, i) => joints.set(j.id, { ...j, value: values[i] }));
    this.view = { bodies, nodes, joints };
    return this.view;
  }

  // ── Actuators ─────────────────────────────────────────────────────────────

  getActuator(id: string): ActuatorDef | undefined {
    return this.actuators.find(a => a.id === id);
  }

  getActuatorValue(id: string): number {
    return this.handle.actuatorValue(id);
  }

  /** Drive range: limits of the joint with the actuator's id, else a default range. */
  getActuatorLimits(id: string): [number, number] {
    const [lo, hi] = this.handle.actuatorLimits(id);
    return [lo, hi];
  }

  /** Sets the drive range (edits the joint with the actuator's id, creating it if needed). */
  setActuatorLimits(id: string, limits: [number, number]): void {
    const actuator = this.getActuator(id);
    if (!actuator) throw new Error(`Unknown actuator "${id}"`);
    const ordered: [number, number] = [Math.min(...limits), Math.max(...limits)];
    const joint = this.definition.system.joints.find(j => j.id === id);
    if (joint) joint.limits = ordered;
    else this.definition.system.joints.push({ id, type: actuator.type, axis: axisVector(actuator.axis), limits: ordered });
    this.refresh();
  }

  actuatorGroups(): Array<{ group: string; actuators: string[] }> {
    return JSON.parse(this.handle.actuatorGroupsJson());
  }

  getGroupFraction(group: string): number {
    return this.handle.groupFraction(group);
  }

  // ── Solving ───────────────────────────────────────────────────────────────

  /** Runs the solving sequence; never throws. */
  solve(): SolveResult {
    return this.changed(result(this.handle.solve()));
  }

  /** Drives one actuator (stepwise for large moves) and solves. */
  drive(id: string, value: number): SolveResult {
    return this.changed(result(call(() => this.handle.drive(id, value))));
  }

  /** Drives several actuators together and solves. */
  driveTo(targets: Record<string, number>): SolveResult {
    return this.changed(result(call(() => this.handle.driveTo(JSON.stringify(targets)))));
  }

  /** Drives every actuator of a group to `fraction` (0–1) of its range. */
  driveGroup(group: string, fraction: number): SolveResult {
    return this.changed(result(call(() => this.handle.driveGroup(group, fraction))));
  }

  // ── Poses ─────────────────────────────────────────────────────────────────

  private syncPoses(): void {
    const poses = JSON.parse(this.handle.posesJson()) as PoseDef[];
    if (poses.length) this.definition.poses = poses;
    else delete this.definition.poses;
  }

  /** Saves the current actuator values as a pose; returns its name. */
  capturePose(name?: string): string {
    const saved = this.handle.capturePose(name ?? null);
    this.syncPoses();
    return saved;
  }

  renamePose(from: string, to: string): boolean {
    const ok = this.handle.renamePose(from, to);
    this.syncPoses();
    return ok;
  }

  removePose(name: string): void {
    this.handle.removePose(name);
    this.syncPoses();
  }

  /** Drives all actuators to `from + t·(to − from)` between two poses and solves. */
  blendPoses(from: string, to: string, t: number): SolveResult {
    return this.changed(result(call(() => this.handle.blendPoses(from, to, t))));
  }

  // ── Simulation lifecycle ──────────────────────────────────────────────────

  get isSimulating(): boolean {
    return this.handle.isSimulating();
  }

  /** Freezes the definition pose, resets the drives and solves. */
  startSimulation(): SolveResult {
    return this.changed(result(this.handle.startSimulation()));
  }

  /** Returns to the definition pose. */
  stopSimulation(): void {
    this.handle.stopSimulation();
    this.changed(undefined);
  }

  /** Every joint with the pivot it acts about. */
  jointFrames(): JointFrame[] {
    return JSON.parse(this.handle.jointFramesJson());
  }

  // ── Editing helpers (on `definition`; call `refresh()` afterwards) ─────────

  /** Node definition and its body (undefined for fixed nodes). */
  findNode(id: string): { node: NodeDef | GlobalNodeDef; body?: BodyDef } | undefined {
    for (const body of this.definition.system.bodies) {
      const node = body.nodes.find(n => n.id === id);
      if (node) return { node, body };
    }
    const node = this.definition.system.globalNodes.find(n => n.id === id);
    return node ? { node } : undefined;
  }

  /** Error message for a new id, or null when it is free. */
  validateNewId(kind: ElementKind, id: string): string | null {
    const trimmed = id.trim();
    if (!trimmed) return 'ID cannot be empty';
    if (trimmed !== id) return 'ID cannot start or end with whitespace';
    const taken =
      kind === 'node' ? this.findNode(id) !== undefined
      : kind === 'body' ? this.definition.system.bodies.some(b => b.id === id)
      : this.getActuator(id) !== undefined;
    return taken ? `${kind[0].toUpperCase()}${kind.slice(1)} '${id}' already exists` : null;
  }

  addBody(id: string): BodyDef {
    const body: BodyDef = { id, transform: [...IDENTITY_MAT16], nodes: [] };
    this.definition.system.bodies.push(body);
    return body;
  }

  /** Removes a body with its nodes. */
  removeBody(id: string): void {
    this.definition.system.bodies = this.definition.system.bodies.filter(b => b.id !== id);
  }

  /** Adds a node at the body origin, or a fixed node at the world origin. */
  addNode(id: string, bodyId?: string): void {
    const body = bodyId ? this.definition.system.bodies.find(b => b.id === bodyId) : undefined;
    if (body) body.nodes.push({ id, localTransform: [...IDENTITY_MAT16] });
    else this.definition.system.globalNodes.push({ id, absoluteTransform: [...IDENTITY_MAT16] });
  }

  removeNode(id: string): void {
    const sys = this.definition.system;
    sys.bodies.forEach(b => { b.nodes = b.nodes.filter(n => n.id !== id); });
    sys.globalNodes = sys.globalNodes.filter(n => n.id !== id);
  }

  addActuator(id: string): ActuatorDef {
    const actuator: ActuatorDef = { id, type: 'revolute', axis: 'z', pivotNode: '', movingBodies: [] };
    this.actuators.push(actuator);
    return actuator;
  }

  removeActuator(id: string): void {
    this.definition.actuators = this.actuators.filter(a => a.id !== id);
  }

  /** Appends an empty convergence loop to the sequence. */
  addLoop(): LoopDef {
    const loop: LoopDef = {
      type: 'loop',
      max_iterations: 100,
      condition: { type: 'distance_less_than', nodeA: '', nodeB: '', threshold: 0.01 },
      steps: [],
    };
    this.sequence.push(loop);
    return loop;
  }

  /** Appends an align step to a loop, backed by a new revolute joint. */
  addAlignStep(loop: LoopDef): string {
    const joints = this.definition.system.joints;
    let n = joints.length + 1;
    while (joints.some(j => j.id === `joint_${n}`)) n++;
    const id = `joint_${n}`;
    joints.push({ id, type: 'revolute', axis: [0, 0, 1], limits: [-Math.PI, Math.PI] });
    loop.steps.push({
      type: 'operation',
      operation: { type: 'align_node', effectorNode: '', targetNode: '', pivotNode: '', jointId: id, movingBodies: [] },
    });
    return id;
  }
}

/**
 * Independent reference solver run alongside a mechanism. Create it when the
 * simulation starts (reference pose) and call `update` after every drive.
 */
export class SolverComparator {
  private readonly mechanism: Mechanism;
  private readonly handle: WasmComparatorHandle;

  constructor(mechanism: Mechanism) {
    this.mechanism = mechanism;
    this.handle = new (wasm().WasmComparator)(mechanism.wasmHandle);
  }

  update(wiggle: SolveResult): SolverComparison {
    const raw = JSON.parse(this.handle.update(this.mechanism.wasmHandle, JSON.stringify(wiggle)));
    return {
      ...raw,
      solution: { bodies: new Map(Object.entries(raw.solution.bodies)), nodes: new Map(Object.entries(raw.solution.nodes)) },
    } as SolverComparison;
  }

  free(): void {
    this.handle.free();
  }
}
