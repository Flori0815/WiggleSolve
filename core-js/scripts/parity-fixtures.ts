/**
 * Freezes the behaviour of the TypeScript core as golden data for the Rust
 * core: every demo is driven through a fixed scenario and the convergence and
 * node positions of both solvers are recorded.
 */
import * as fs from 'fs';
import * as path from 'path';
import { Mechanism } from '../src/simulation/Mechanism';
import { SolverComparator } from '../src/solver/tree/compare';

const ROOT = path.resolve(__dirname, '../..');
const round = (v: number) => Math.round(v * 1e7) / 1e7;
const out: Record<string, unknown> = {};

for (const dir of ['demos', 'definitions']) {
  for (const file of fs.readdirSync(path.join(ROOT, dir)).filter(f => f.endsWith('.json')).sort()) {
    const def = JSON.parse(fs.readFileSync(path.join(ROOT, dir, file), 'utf8'));
    const m = Mechanism.fromDefinition(def);
    const cmp = new SolverComparator(m);
    const steps: unknown[] = [];
    const record = (label: string, wiggle: ReturnType<Mechanism['solve']>) => {
      const c = cmp.update(wiggle);
      steps.push({
        label,
        actuators: Object.fromEntries(m.actuators.map(a => [a.id, round(m.getActuatorValue(a.id))])),
        wiggle: { converged: wiggle.converged, nodes: Object.fromEntries([...m.system.nodes].map(([id, n]) => [id, n.absoluteTransform.getTranslation().map(round)])) },
        tree: { converged: c.tree.converged, mobility: c.tree.mobility, nodes: Object.fromEntries([...c.solution.nodes].map(([id, p]) => [id, p.map(round)])) },
      });
    };
    record('start', m.startSimulation());
    const groups = m.actuatorGroups();
    if (groups.length) {
      for (const { group } of groups) record(`group ${group} 0.6`, m.driveGroup(group, 0.6));
    } else {
      for (const a of m.actuators.slice(0, 3)) {
        const [lo, hi] = m.getActuatorLimits(a.id);
        record(`${a.id} 0.6`, m.drive(a.id, lo + 0.6 * (hi - lo)));
      }
    }
    out[`${dir}/${file}`] = { tolerance: Math.max(0, ...def.sequence.map((l: { condition: { threshold: number } }) => l.condition.threshold)), steps };
  }
}
fs.writeFileSync(path.join(ROOT, 'crates/wigglesolve/tests/fixtures/parity.json'), JSON.stringify(out));
console.log(`wrote ${Object.keys(out).length} mechanisms`);
