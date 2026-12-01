/** Definition format (see docs/definition-format.md) and solver results. */

export type AxisName = 'x' | 'y' | 'z';
export type JointType = 'revolute' | 'prismatic';
/** Column-major 4×4 matrix (translation at 12, 13, 14). */
export type Mat16 = number[];
export type Vec3 = [number, number, number];

export interface LookAt {
  axis: AxisName;
  target: string;
  rollAxis?: AxisName;
  rollTarget?: string;
}

export interface NodeDef {
  id: string;
  localTransform: Mat16;
  lookAt?: LookAt;
  anchor?: boolean;
}

/** Triangle mesh in the body frame, for representation only. */
export interface MeshVisual {
  type: 'mesh';
  vertices: number[];
  indices: number[];
  color?: string;
  opacity?: number;
}

export interface BodyDef {
  id: string;
  /** Explicit world placement; omitted = placed by the loader. */
  transform?: Mat16;
  nodes: NodeDef[];
  visuals?: MeshVisual[];
}

export interface GlobalNodeDef {
  id: string;
  absoluteTransform: Mat16;
  anchor?: boolean;
}

export interface JointDef {
  id: string;
  type: JointType;
  axis: Vec3;
  limits: [number, number];
}

export interface OutputDef {
  pivotNode: string;
  movingBodies: string[];
  ratio?: number;
}

export interface ActuatorDef {
  id: string;
  type: JointType;
  axis: AxisName;
  pivotNode: string;
  movingBodies: string[];
  group?: string;
  outputs?: OutputDef[];
}

export interface LoopJoint {
  jointId: string;
  pivotNode: string;
  movingBodies: string[];
}

export interface AlignNodeOperation {
  type: 'align_node';
  effectorNode: string;
  targetNode: string;
  pivotNode: string;
  jointId: string;
  movingBodies: string[];
  damping?: number;
}

export interface CloseLoopsOperation {
  type: 'close_loops';
  joints: LoopJoint[];
  pairs: Array<[string, string]>;
  damping?: number;
}

export type Operation = AlignNodeOperation | CloseLoopsOperation;

export interface StepDef {
  type: 'operation';
  operation: Operation;
}

export interface DistanceCondition {
  type: 'distance_less_than';
  nodeA: string;
  nodeB: string;
  threshold: number;
}

export interface AllDistancesCondition {
  type: 'all_distances_less_than';
  pairs: Array<[string, string]>;
  threshold: number;
}

export type Condition = DistanceCondition | AllDistancesCondition;

export interface LoopDef {
  type: 'loop';
  max_iterations: number;
  condition: Condition;
  steps: StepDef[];
}

export interface PoseDef {
  name: string;
  values: Record<string, number>;
}

export interface MechanismDefinition {
  name: string;
  description: string;
  system: { bodies: BodyDef[]; globalNodes: GlobalNodeDef[]; joints: JointDef[] };
  actuators: ActuatorDef[];
  sequence: LoopDef[];
  poses?: PoseDef[];
}

export interface SolveResult {
  converged: boolean;
  /** Set when the sequence could not run (e.g. it references a missing node). */
  error?: string;
  /** When not converged: solver joints that ended at one of their limits. */
  jointsAtLimit?: string[];
}

/** A joint with the pivot node it acts about (axis in the pivot's frame). */
export interface JointFrame {
  jointId: string;
  type: JointType;
  axis: Vec3;
  pivotNode: string;
  role: 'actuator' | 'solver';
}

export type ComparisonVerdict = 'agree' | 'differ' | 'not-unique' | 'convergence' | 'both-failed';

export interface SolverComparison {
  verdict: ComparisonVerdict;
  /** Largest loop tolerance of the mechanism (length units). */
  tolerance: number;
  /** How far two correct solutions may be apart. */
  allowedDeviation: number;
  wiggle: SolveResult;
  tree: { converged: boolean; iterations: number; residual: number; mobility: number; amplification: number };
  maxDeviation: number;
  rmsDeviation: number;
  /** Bodies sorted by deviation, largest first. */
  bodies: Array<{ body: string; max: number }>;
  /** The reference pose, for display. */
  solution: { bodies: Map<string, Mat16>; nodes: Map<string, Vec3> };
}
