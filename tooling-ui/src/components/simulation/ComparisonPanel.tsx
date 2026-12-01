import type { ComparisonVerdict, SolverComparison } from '@wigglesolve/core';
import type { SolverMode } from '../../hooks/useMechanism';

type Props = {
  mode: SolverMode;
  onMode: (mode: SolverMode) => void;
  comparison: SolverComparison | null;
};

const MODES: Array<{ id: SolverMode; label: string; hint: string }> = [
  { id: 'wiggle', label: 'WiggleSolve', hint: 'The solving sequence of the definition.' },
  { id: 'reference', label: 'Reference', hint: 'Independent tree + Levenberg–Marquardt solver (ported from SolidCraft); the viewport shows its pose.' },
  { id: 'both', label: 'Both', hint: 'Both solvers; the reference pose is overlaid in cyan and the deviation shown below.' },
];

const VERDICT: Record<ComparisonVerdict, { text: string; tone: 'converged' | 'timeout' | 'error' }> = {
  agree: { text: 'Both solvers agree', tone: 'converged' },
  differ: { text: 'Same unique pose expected, but the solutions differ', tone: 'error' },
  'not-unique': { text: 'Both closed, but the pose is not unique — different valid solutions', tone: 'timeout' },
  convergence: { text: 'Only one solver closed the loops', tone: 'error' },
  'both-failed': { text: 'Neither solver closed the loops', tone: 'timeout' },
};

/** Length with an adaptive unit (model units are metres). */
function length(v: number): string {
  if (!Number.isFinite(v)) return '—';
  if (v < 1e-3) return `${(v * 1e6).toFixed(1)} µm`;
  if (v < 1) return `${(v * 1e3).toFixed(2)} mm`;
  return `${v.toFixed(3)} m`;
}

/** Solver choice and, with both solvers, their side-by-side result and deviation. */
export const ComparisonPanel = ({ mode, onMode, comparison: c }: Props) => (
  <section className="section comparison">
    <header className="section-header">
      <h3>Solver</h3>
    </header>
    <div className="segmented small" role="radiogroup" aria-label="Solver">
      {MODES.map(m => (
        <button key={m.id} role="radio" aria-checked={mode === m.id} className={mode === m.id ? 'active' : ''} onClick={() => onMode(m.id)}>
          {m.label}
        </button>
      ))}
    </div>
    <p className="field-hint">{MODES.find(m => m.id === mode)!.hint}</p>
    {mode === 'both' && c && (
      <>
        <div className={`status status-${VERDICT[c.verdict].tone}`} role="status">{VERDICT[c.verdict].text}</div>
        <table className="comparison-table">
          <thead>
            <tr><th /><th>WiggleSolve</th><th>Reference</th></tr>
          </thead>
          <tbody>
            <tr>
              <th>Loops</th>
              <td>{c.wiggle.error ? 'error' : c.wiggle.converged ? 'closed' : 'open'}</td>
              <td>{c.tree.converged ? 'closed' : 'open'}</td>
            </tr>
            <tr><th>Method</th><td>sequence (CCD / LM steps)</td><td>tree + LM, {c.tree.iterations} it.</td></tr>
            <tr><th>Largest gap</th><td>≤ {length(c.tolerance)}</td><td>{length(c.tree.residual)}</td></tr>
            <tr><th>Mobility</th><td>—</td><td>{c.tree.mobility === 0 ? 'none (unique)' : `${c.tree.mobility} free`}</td></tr>
          </tbody>
        </table>
        <div className="comparison-deviation">
          <div><span className="field-label">Max deviation</span><strong>{length(c.maxDeviation)}</strong></div>
          <div><span className="field-label">RMS deviation</span><strong>{length(c.rmsDeviation)}</strong></div>
          <div title="How far two correct solutions may differ: loop tolerance amplified through the linkage">
            <span className="field-label">Allowed</span><strong>{c.verdict === 'not-unique' ? '—' : length(c.allowedDeviation)}</strong>
          </div>
        </div>
        {c.bodies.length > 0 && (
          <details>
            <summary className="field-label">Largest deviations by body</summary>
            <ul className="plain-list">
              {c.bodies.slice(0, 8).map(b => <li key={b.body}>{b.body} <span className="muted">{length(b.max)}</span></li>)}
            </ul>
          </details>
        )}
      </>
    )}
  </section>
);
