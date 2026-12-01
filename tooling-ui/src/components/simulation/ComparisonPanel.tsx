import type { ComparisonVerdict, SolverComparison } from '@wigglesolve/core';

type Props = {
  enabled: boolean;
  onToggle: (on: boolean) => void;
  showGhost: boolean;
  onToggleGhost: (on: boolean) => void;
  comparison: SolverComparison | null;
};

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

/** Side-by-side result of WiggleSolve and the independent reference solver. */
export const ComparisonPanel = ({ enabled, onToggle, showGhost, onToggleGhost, comparison: c }: Props) => (
  <section className="section comparison">
    <header className="section-header">
      <h3>Solver comparison</h3>
      <label className="checkbox-field">
        <input type="checkbox" checked={enabled} onChange={e => onToggle(e.target.checked)} />
        Compare
      </label>
    </header>
    {!enabled && (
      <p className="field-hint">
        Solve every pose a second time with an independent reference solver (spanning tree + bounded
        Levenberg–Marquardt, ported from SolidCraft) and show both results and their deviation.
      </p>
    )}
    {enabled && c && (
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
        <label className="checkbox-field">
          <input type="checkbox" checked={showGhost} onChange={e => onToggleGhost(e.target.checked)} />
          Show reference pose in the viewport
        </label>
      </>
    )}
  </section>
);
