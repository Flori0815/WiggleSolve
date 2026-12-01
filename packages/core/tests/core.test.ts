/**
 * The TypeScript wrapper over the WebAssembly core. The engine itself is
 * tested in Rust (crates/wigglesolve/tests); these tests cover the binding.
 */
import * as fs from 'fs';
import * as path from 'path';
import {
  conditionFromPairs, conditionPairs, DefinitionError, formatDefinition, generatedDemos, getTranslation, Mechanism,
  meshFromWorldTriangles, rotationZMat16, safeParseDefinition, SolverComparator, translationMat16, validateDefinition,
  withTranslation, axisName, axisVector, coreVersion, init, rotationXMat16, rotationYMat16,
} from '../src/node';

const DEMOS = path.resolve(__dirname, '../../../demos');
const demo = (file: string) => JSON.parse(fs.readFileSync(path.join(DEMOS, file), 'utf8'));
const DEG = Math.PI / 180;

test('loads, exposes the system and drives', async () => {
  await init();
  const m = Mechanism.fromDefinition(demo('dropped_hinge_flap.json'));
  expect(m.name).toMatch(/Dropped-Hinge/);
  expect(m.system.bodies.get('flap_1')!.visuals.length).toBeGreaterThan(0);
  expect(m.system.nodes.get('flap_1_lug')!.body).toBe('flap_1');
  expect(m.system.bodies.get('flap_1')!.nodes).toContain('flap_1_lug');
  const before = getTranslation(m.system.nodes.get('flap_1_lug')!.absolute);
  expect(m.startSimulation().converged).toBe(true);
  expect(m.isSimulating).toBe(true);
  expect(m.drive('gra_1', 30 * DEG).converged).toBe(true);
  expect(m.getActuatorValue('gra_1')).toBeCloseTo(30 * DEG, 9);
  expect(m.system.joints.get('flap_split_rot')!.value).toBeGreaterThan(10 * DEG);
  expect(m.driveTo({ gra_1: 40 * DEG, gra_2: 40 * DEG }).converged).toBe(true);
  expect(m.getActuatorLimits('gra_2')).toEqual([0, expect.closeTo(60 * DEG, 9)]);
  m.stopSimulation();
  expect(getTranslation(m.system.nodes.get('flap_1_lug')!.absolute)).toEqual(before.map(v => expect.closeTo(v, 9)));
  expect(m.jointFrames().some(f => f.jointId === 'gra_1' && f.role === 'actuator')).toBe(true);
  expect(() => m.drive('nope', 1)).toThrow('Unknown actuator "nope"');
  m.free();
});

test('groups, poses and comparison', () => {
  const m = Mechanism.fromDefinition(demo('widebody_wing.json'));
  expect(m.actuatorGroups().map(g => g.group)).toEqual(['Leading edge', 'Flaps', 'Flaperon', 'Aileron', 'Spoilers']);
  const cmp = new SolverComparator(m);
  cmp.update(m.startSimulation());
  const c = cmp.update(m.driveGroup('Flaps', 0.6));
  expect(c.verdict).toBe('agree');
  expect(c.solution.bodies.get('ibflap_flap_1')).toHaveLength(16);
  expect(c.solution.nodes.get('ibflap_flap_1_lug')).toHaveLength(3);
  expect(m.getGroupFraction('Flaps')).toBeCloseTo(0.6, 9);
  expect(m.capturePose()).toBe('Pose 1');
  expect(m.poses.map(p => p.name)).toEqual(['Pose 1']);
  expect(m.renamePose('Pose 1', 'Landing')).toBe(true);
  expect(m.definition.poses![0].name).toBe('Landing');
  expect(m.blendPoses('Landing', Mechanism.NEUTRAL_POSE, 1).converged).toBe(true);
  expect(m.getGroupFraction('Flaps')).toBeCloseTo(0, 9);
  m.removePose('Landing');
  expect(m.definition.poses).toBeUndefined();
  cmp.free();
});

test('editing the definition and rebuilding', () => {
  const m = Mechanism.fromDefinition(demo('three_link_arm.json'));
  expect(m.validateNewId('body', 'link1_body')).toMatch(/already exists/);
  expect(m.validateNewId('node', ' x')).toMatch(/whitespace/);
  expect(m.validateNewId('actuator', '')).toMatch(/empty/);
  m.addBody('extra');
  m.addNode('extra_tip', 'extra');
  m.addNode('fixed');
  const tip = m.findNode('extra_tip')!;
  if ('localTransform' in tip.node) tip.node.localTransform = withTranslation(tip.node.localTransform, [1, 2, 3]);
  expect(m.refresh()).toEqual([]);
  expect(getTranslation(m.system.nodes.get('extra_tip')!.absolute)).toEqual([1, 2, 3]);
  expect(m.system.nodes.get('fixed')!.body).toBeNull();
  const a = m.addActuator('a');
  a.pivotNode = 'extra_tip';
  a.movingBodies = ['extra'];
  m.setActuatorLimits('a', [1, -1]);
  expect(m.getActuatorLimits('a')).toEqual([-1, 1]);
  const loop = m.addLoop();
  expect(m.addAlignStep(loop)).toMatch(/^joint_\d+$/);
  expect(m.refresh()).toEqual([]);
  m.removeActuator('a');
  m.removeNode('fixed');
  m.removeBody('extra');
  expect(m.refresh()).toEqual([]);
  expect(m.system.bodies.has('extra')).toBe(false);
  // Invalid edits keep the last good build.
  m.sequence[0].condition.threshold = -1;
  expect(m.refresh()[0]).toMatch(/threshold/);
  expect(m.system.bodies.has('link1_body')).toBe(true);
  expect(m.toDefinition().system.bodies.every(b => b.transform)).toBe(true);
  expect(() => m.setActuatorLimits('missing', [0, 1])).toThrow('Unknown actuator');
});

test('validation and helpers', () => {
  expect(() => Mechanism.fromDefinition({ name: 1 })).toThrow(DefinitionError);
  try {
    Mechanism.fromDefinition('{"name": 1}');
  } catch (e) {
    expect((e as DefinitionError).issues[0]).toMatch(/^\[name\]/);
  }
  expect(validateDefinition(demo('periscope.json'))).toEqual([]);
  expect(safeParseDefinition({}).success).toBe(false);
  const ok = safeParseDefinition(demo('periscope.json'));
  expect(ok.success && ok.definition.name).toBeTruthy();
  for (const [file, def] of Object.entries(generatedDemos())) {
    expect(formatDefinition(def)).toBe(fs.readFileSync(path.join(DEMOS, file), 'utf8'));
  }
  const mesh = meshFromWorldTriangles(translationMat16(1, 0, 0), [1, 0, 0, 2, 0, 0, 1, 1, 0], { scale: 1, color: '#fff' });
  expect(mesh).toEqual({ type: 'mesh', vertices: [0, 0, 0, 1, 0, 0, 0, 1, 0], indices: [0, 1, 2], color: '#fff' });
  expect(rotationZMat16(Math.PI / 2)[1]).toBeCloseTo(1, 12);
  expect(rotationXMat16(Math.PI / 2)[6]).toBeCloseTo(1, 12);
  expect(rotationYMat16(Math.PI / 2)[8]).toBeCloseTo(1, 12);
  expect(axisName([0, -0.9, 0.1])).toBe('y');
  expect(axisVector('z')).toEqual([0, 0, 1]);
  const pairs: Array<[string, string]> = [['a', 'b'], ['c', 'd']];
  expect(conditionPairs(conditionFromPairs(pairs, 0.1))).toEqual(pairs);
  expect(conditionFromPairs([['a', 'b']], 0.1).type).toBe('distance_less_than');
  expect(coreVersion()).toMatch(/^\d+\.\d+\.\d+$/);
});
