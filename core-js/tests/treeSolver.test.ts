import * as fs from 'fs';
import * as path from 'path';
import { parseDefinition } from '../src/definition';
import { rank } from '../src/math/linalg';
import { droppedHingeFlap, widebodyWing } from '../src/mechanisms';
import { Mechanism } from '../src/simulation/Mechanism';
import { boundedStep, jacobian, largest, leastSquares } from '../src/solver/tree/leastSquares';
import { identity, invertRigid, mul, normalize, rotation } from '../src/solver/tree/mat';
import { SolverComparator, TreeSolver } from '../src/solver/tree';
import { Node } from '../src/elements/Node';

const DEG = Math.PI / 180;
const demo = (file: string): unknown => JSON.parse(fs.readFileSync(path.resolve(__dirname, '../../demos', file), 'utf8'));

describe('leastSquares (SolidCraft port)', () => {
  test('solves a nonlinear system', () => {
    const x = [0.5, 0.5];
    const r = leastSquares(([a, b]) => [a * a + b * b - 1, a - b], x, [[-Infinity, Infinity], [-Infinity, Infinity]], 1e-12);
    expect(r.converged).toBe(true);
    expect(x[0]).toBeCloseTo(Math.SQRT1_2, 10);
  });

  test('respects bounds and reports what it cannot reach', () => {
    const x = [0];
    const r = leastSquares(([a]) => [a - 2], x, [[-1, 1]], 1e-9);
    expect(r.converged).toBe(false);
    expect(x[0]).toBe(1);
    expect(r.residual).toBeCloseTo(1);
  });

  test('handles empty unknowns, undefined residuals and stalls', () => {
    expect(leastSquares(() => [0], [], [], 1e-9)).toEqual({ converged: true, iterations: 0, residual: 0 });
    expect(leastSquares(() => null, [1], [[-1, 1]], 1e-9).converged).toBe(false);
    let calls = 0;
    expect(leastSquares(() => (++calls > 1 ? null : [1]), [0], [[-1, 1]], 1e-9).converged).toBe(false);
    // A residual no value changes: no step improves, the solve stops.
    expect(leastSquares(() => [1], [0], [[-1, 1]], 1e-9)).toMatchObject({ converged: false, residual: 1 });
    // Tiny improvements stall out before 50 iterations.
    const stall = leastSquares(([a]) => [1 + 1e-9 * Math.exp(-a)], [0], [[-Infinity, Infinity]], 1e-9);
    expect(stall.iterations).toBeLessThan(50);
    expect(jacobian(() => null, [0], 1)).toBeNull();
    // Linear convergence (a¹⁰): still improving after the iteration budget.
    const slow = leastSquares(([a]) => [a ** 10], [1], [[-Infinity, Infinity]], 1e-40);
    expect(slow).toMatchObject({ converged: false, iterations: 50 });
    expect(largest([-3, 2])).toBe(3);
  });

  test('boundedStep holds values at bounds and lets them go again', () => {
    const A = [[2, 0], [0, 2]];
    expect(boundedStep(A, [4, -1], [0, 0], [[-1, 1], [-1, 1]])).toEqual([1, -0.5]);
    expect(boundedStep(A, [-4, 1], [0, 0], [[-1, 1], [-1, 1]])).toEqual([-1, 0.5]);
    // Coupled: holding the first at its bound pulls the second back inside.
    expect(boundedStep([[2, 1], [1, 2]], [4, 0], [0, 0], [[-1, 1], [-5, 5]])).toEqual([1, -0.5]);
    expect(boundedStep([[0, 0], [0, 0]], [1, 1], [0, 0], [[-1, 1], [-1, 1]])).toBeNull();
    // A value held at a bound is let go again when the step does better with it inside.
    const released = boundedStep([[13.5, 12], [12, 13.5]], [-4, 0], [0, 0], [[-1, 1], [-1, 1]])!;
    expect(released[0]).toBe(-1);
    expect(released[1]).toBeCloseTo(8 / 9, 12);
    // Holding and releasing can keep alternating: the last step is used after 3n + 3 passes.
    expect(boundedStep([[18.5, 12, 18], [12, 8.5, 12], [18, 12, 19.5]], [4, 0, -4], [0, 0, 0], [[-1, 1], [-1, 1], [-1, 1]]))
      .toEqual([1, 1, -1]);
  });
});

describe('tree solver geometry helpers', () => {
  test('rigid inverse, rotation, rank', () => {
    const m = mul(rotation(normalize([1, 2, 3]), 0.7), [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 4, 5, 6, 1]);
    mul(m, invertRigid(m)).forEach((v, i) => expect(v).toBeCloseTo(identity()[i], 12));
    expect(normalize([0, 0, 0])).toEqual([0, 0, 0]);
    expect(rank([[1, 2], [2, 4]])).toBe(1);
    expect(rank([])).toBe(0);
  });
});

describe('TreeSolver', () => {
  test('agrees with WiggleSolve on the dropped-hinge flap, including independent drives', () => {
    const m = Mechanism.fromDefinition(droppedHingeFlap());
    const cmp = new SolverComparator(m);
    expect(cmp.update(m.startSimulation()).verdict).toBe('agree');
    for (const [a, b] of [[30, 30], [60, 20], [10, 45]]) {
      m.drive('gra_1', a * DEG);
      const r = cmp.update(m.drive('gra_2', b * DEG));
      expect(r.verdict).toBe('agree');
      expect(r.tree.mobility).toBe(0);
      expect(r.maxDeviation).toBeLessThan(1e-4);
      expect(r.bodies[0].max).toBe(r.maxDeviation);
    }
  });

  test('allows the deviation the loop tolerance permits through the linkage', () => {
    const m = Mechanism.fromDefinition(demo('periscope.json'));
    const w = m.startSimulation();
    const cmp = new SolverComparator(m);
    cmp.update(w);
    const r = cmp.update(m.drive('raise_joint', 1.25));
    expect(r.tree.amplification).toBeGreaterThan(1);
    expect(r.allowedDeviation).toBeCloseTo(2 * r.tolerance * r.tree.amplification, 10);
    expect(r.maxDeviation).toBeGreaterThan(2 * r.tolerance);
    expect(r.verdict).toBe('agree');
  });

  test('agrees on the complete wing', () => {
    const m = Mechanism.fromDefinition(widebodyWing());
    const cmp = new SolverComparator(m);
    cmp.update(m.startSimulation());
    for (const g of ['Flaps', 'Spoilers', 'Aileron']) {
      const r = cmp.update(m.driveGroup(g, 0.7));
      expect(r.verdict).toBe('agree');
      expect(r.rmsDeviation).toBeLessThan(1e-4);
    }
  });

  test('flags redundant mechanisms as not unique', () => {
    const m = Mechanism.fromDefinition(demo('three_link_arm.json'));
    const cmp = new SolverComparator(m);
    cmp.update(m.startSimulation());
    const r = cmp.update(m.drive('j1', 1));
    expect(r.verdict).toBe('not-unique');
    expect(r.tree.mobility).toBe(1);
  });

  test('reports both failing and differing convergence', () => {
    const crane = Mechanism.fromDefinition(demo('hydraulic_crane.json'));
    const cmp = new SolverComparator(crane);
    expect(cmp.update(crane.startSimulation()).verdict).toBe('both-failed');
    expect(cmp.update({ converged: true }).verdict).toBe('convergence');
  });

  test('actuator outputs and repeated joint uses', () => {
    const def = parseDefinition(demo('three_link_arm.json'));
    def.sequence = [];
    def.actuators = [{
      id: 'shaft', type: 'revolute', axis: 'z', pivotNode: 'base_pivot', movingBodies: ['link1_body', 'link2_body', 'link3_body'],
      outputs: [{ pivotNode: 'link2_end', movingBodies: ['link3_body'], ratio: 2 }, { pivotNode: 'link2_end', movingBodies: ['link3_body'] }],
    }];
    const r = new TreeSolver(def).solve(new Map([['shaft', 0.1]]));
    const m = Mechanism.fromDefinition(def);
    m.setActuatorValue('shaft', 0.1);
    const ours = m.system.nodes.get('link3_end')!.absoluteTransform.getTranslation();
    r.nodes.get('link3_end')!.forEach((v, i) => expect(v).toBeCloseTo(ours[i], 5));
    // The same joint used twice at the same pivot on the same bodies is one degree of freedom.
    const twice = parseDefinition(demo('three_link_arm.json'));
    const loop = twice.sequence[0];
    loop.steps.push(loop.steps[0]);
    expect(new TreeSolver(twice).solve(new Map()).converged).toBe(true);
  });

  test('compares only nodes both solvers know', () => {
    const empty = Mechanism.fromDefinition({ name: 'e', description: '', system: { bodies: [], joints: [] }, actuators: [], sequence: [] });
    expect(new SolverComparator(empty).update({ converged: true })).toMatchObject({ verdict: 'agree', rmsDeviation: 0, bodies: [] });
    const m = Mechanism.fromDefinition(droppedHingeFlap());
    const cmp = new SolverComparator(m);
    m.system.addNode(new Node('added_later'), 'flap_1');
    expect(cmp.update(m.startSimulation()).verdict).toBe('agree');
  });

  test('flags unique poses further apart than the tolerance', () => {
    const m = Mechanism.fromDefinition(droppedHingeFlap());
    const cmp = new SolverComparator(m);
    m.startSimulation();
    m.system.bodies.get('flap_1')!.transform = m.system.bodies.get('flap_1')!.transform.translate(0, 0.1, 0);
    m.system.updateForwardKinematics();
    expect(cmp.update({ converged: true }).verdict).toBe('differ');
  });

  test('mechanisms without loops place directly from the drives', () => {
    const s = new TreeSolver(parseDefinition(demo('three_link_arm.json')));
    const free = s.solve(new Map(), new Map());
    expect(free.converged).toBe(true);
    const noLoops = parseDefinition(demo('three_link_arm.json'));
    noLoops.sequence = [];
    const r = new TreeSolver(noLoops).solve(new Map([['j1', Math.PI / 2]]));
    expect(r.converged).toBe(true);
    expect(r.nodes.get('link1_end')![1]).toBeCloseTo(1.5, 5);
    // Unknown pivots and joints are skipped.
    noLoops.actuators.push({ id: 'ghost', type: 'revolute', axis: 'z', pivotNode: 'missing', movingBodies: ['link1_body'] });
    noLoops.sequence = [{ type: 'loop', max_iterations: 1, condition: { type: 'distance_less_than', nodeA: 'link3_end', nodeB: 'nowhere', threshold: 0.1 },
      steps: [{ type: 'operation', operation: { type: 'align_node', effectorNode: 'a', targetNode: 'b', pivotNode: 'base_pivot', jointId: 'nope', movingBodies: ['link1_body'] } }] }];
    expect(new TreeSolver(noLoops).solve(new Map()).converged).toBe(true);
    // A pivot that is no node of the bodies above mounts the joint on the first of them.
    const global = parseDefinition(demo('three_link_arm.json'));
    global.actuators = [];
    const step = global.sequence[0].steps[1].operation;
    if (step.type === 'align_node') step.pivotNode = 'target';
    expect(new TreeSolver(global).solve(new Map()).nodes.has('link3_end')).toBe(true);
  });
});
