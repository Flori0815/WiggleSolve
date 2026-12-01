import { z } from 'zod';

/**
 * JSON interchange format for a complete mechanism: topology (bodies, nodes,
 * joints), manual drives (actuators) and the solving sequence.
 * All matrices are 16-element column-major SE(3) arrays.
 */

const Axis = z.enum(['x', 'y', 'z']);
const Vec3 = z.tuple([z.number(), z.number(), z.number()]);
const Mat16 = z.array(z.number()).length(16);

export const NodeDefSchema = z.object({
  id: z.string(),
  localTransform: Mat16,
});

export const MeshVisualSchema = z.object({
  type: z.literal('mesh'),
  vertices: z.array(z.number()).refine(v => v.length % 3 === 0, 'vertices must be xyz triples'),
  indices: z.array(z.number().int().nonnegative()).refine(i => i.length % 3 === 0, 'indices must be triangles'),
  color: z.string().optional(),
  opacity: z.number().min(0).max(1).optional(),
}).refine(m => m.indices.every(i => i < m.vertices.length / 3), 'index out of range');

export const BodyDefSchema = z.object({
  id: z.string(),
  /**
   * Optional explicit world placement. When omitted, actuated bodies are placed
   * at their actuator's pivot (see `assembleKinematicChain`) and all others at
   * the world origin.
   */
  transform: Mat16.optional(),
  nodes: z.array(NodeDefSchema),
  /** Triangle meshes in the body frame, for representation only. */
  visuals: z.array(MeshVisualSchema).optional(),
});

export const GlobalNodeDefSchema = z.object({
  id: z.string(),
  absoluteTransform: Mat16,
});

export const JointDefSchema = z.object({
  id: z.string(),
  type: z.enum(['revolute', 'prismatic']),
  axis: Vec3,
  limits: z.tuple([z.number(), z.number()]),
});

export const ActuatorDefSchema = z.object({
  id: z.string(),
  type: z.enum(['revolute', 'prismatic']),
  axis: Axis,
  pivotNode: z.string(),
  movingBodies: z.array(z.string()),
  /**
   * Further outputs driven by the same input, e.g. several rotary actuators on
   * one torque shaft. Each moves its bodies about its own pivot (same axis
   * name, in that pivot's frame) by `ratio` × the actuator travel.
   */
  /** Optional drive group (e.g. "Flaps"); the UI offers one master slider per group. */
  group: z.string().optional(),
  outputs: z.array(z.object({
    pivotNode: z.string(),
    movingBodies: z.array(z.string()),
    ratio: z.number().optional(),
  })).optional(),
});

export const StepDefSchema = z.object({
  type: z.literal('operation'),
  operation: z.discriminatedUnion('type', [
    z.object({
      type: z.literal('align_node'),
      effectorNode: z.string(),
      targetNode: z.string(),
      pivotNode: z.string(),
      jointId: z.string(),
      movingBodies: z.array(z.string()),
      damping: z.number().positive().max(1).optional(),
    }),
    z.object({
      type: z.literal('close_loops'),
      joints: z.array(z.object({
        jointId: z.string(),
        pivotNode: z.string(),
        movingBodies: z.array(z.string()),
      })).min(1),
      pairs: z.array(z.tuple([z.string(), z.string()])).min(1),
      damping: z.number().nonnegative().optional(),
    }),
  ]),
});

export const LoopDefSchema = z.object({
  type: z.literal('loop'),
  max_iterations: z.number().int().nonnegative(),
  condition: z.discriminatedUnion('type', [
    z.object({
      type: z.literal('distance_less_than'),
      nodeA: z.string(),
      nodeB: z.string(),
      threshold: z.number().positive(),
    }),
    z.object({
      type: z.literal('all_distances_less_than'),
      pairs: z.array(z.tuple([z.string(), z.string()])).min(1),
      threshold: z.number().positive(),
    }),
  ]),
  steps: z.array(StepDefSchema),
});

/** A named set of actuator values (actuator id → value). */
export const PoseDefSchema = z.object({
  name: z.string(),
  values: z.record(z.string(), z.number()),
});

export const MechanismDefinitionSchema = z.object({
  name: z.string(),
  description: z.string(),
  system: z.object({
    bodies: z.array(BodyDefSchema),
    globalNodes: z.array(GlobalNodeDefSchema).optional().default([]),
    joints: z.array(JointDefSchema),
  }),
  actuators: z.array(ActuatorDefSchema),
  sequence: z.array(LoopDefSchema),
  /** Saved poses to drive to in simulation. */
  poses: z.array(PoseDefSchema).optional(),
});

export type NodeDef = z.infer<typeof NodeDefSchema>;
export type BodyDef = z.infer<typeof BodyDefSchema>;
export type GlobalNodeDef = z.infer<typeof GlobalNodeDefSchema>;
export type JointDef = z.infer<typeof JointDefSchema>;
export type ActuatorDef = z.infer<typeof ActuatorDefSchema>;
export type StepDef = z.infer<typeof StepDefSchema>;
export type LoopDef = z.infer<typeof LoopDefSchema>;
export type PoseDef = z.infer<typeof PoseDefSchema>;
/** Parsed definition (defaults applied). */
export type MechanismDefinition = z.infer<typeof MechanismDefinitionSchema>;
/** Raw definition as written in JSON (optional fields may be missing). */
export type MechanismDefinitionInput = z.input<typeof MechanismDefinitionSchema>;
