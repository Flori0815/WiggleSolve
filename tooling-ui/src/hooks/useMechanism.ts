import { useCallback, useRef, useState } from 'react';
import { Mechanism, safeParseDefinition, SolverComparator } from '@wigglesolve/core';
import type { SolveResult, SolverComparison } from '@wigglesolve/core';

export type AppMode = 'edit' | 'simulate';
/** Which solver drives the view: WiggleSolve, the reference solver, or both overlaid. */
export type SolverMode = 'wiggle' | 'reference' | 'both';
export type SolverStatus =
  | { state: 'idle' }
  | { state: 'converged' }
  | { state: 'timeout'; jointsAtLimit: string[] }
  | { state: 'error'; message: string };

const toStatus = (r: SolveResult): SolverStatus => {
  if (r.error) return { state: 'error', message: r.error };
  return r.converged ? { state: 'converged' } : { state: 'timeout', jointsAtLimit: r.jointsAtLimit ?? [] };
};

const EMPTY = { name: 'Untitled', description: '', system: { bodies: [], globalNodes: [], joints: [] }, actuators: [], sequence: [] };

/**
 * Owns the app's {@link Mechanism} (backed by the WebAssembly core).
 *
 * Edit mode: components edit `mechanism.definition` and call `onChange`, which
 * rebuilds the core from it. Simulate mode: drives go through the core. Every
 * change bumps `version` so views re-read the system snapshot.
 */
export function useMechanism() {
  const [mechanism, setMechanism] = useState(() => Mechanism.fromDefinition(EMPTY));
  /** The live instance, so a replaced one is freed exactly once (also under StrictMode). */
  const current = useRef(mechanism);
  const [version, setVersion] = useState(0);
  const [mode, setMode] = useState<AppMode>('edit');
  const [status, setStatus] = useState<SolverStatus>({ state: 'idle' });
  const [loadError, setLoadError] = useState<string | null>(null);
  /** Increments on every load so the viewport can re-frame the camera. */
  const [loadCount, setLoadCount] = useState(0);

  /** Reference solver runs alongside in 'reference' and 'both' (simulation only). */
  const [solverMode, setSolverModeState] = useState<SolverMode>('wiggle');
  const [comparison, setComparison] = useState<SolverComparison | null>(null);
  const comparator = useRef<SolverComparator | null>(null);

  const bump = useCallback(() => setVersion(v => v + 1), []);

  const dropComparator = useCallback(() => {
    comparator.current?.free();
    comparator.current = null;
  }, []);

  /** Records a solve: status, and the reference solver's result unless only WiggleSolve is used. */
  const report = useCallback((result: SolveResult, solvers = solverMode) => {
    setStatus(toStatus(result));
    if (solvers !== 'wiggle' && comparator.current) {
      setComparison(comparator.current.update(result));
    } else {
      setComparison(null);
    }
  }, [solverMode]);

  /** Call after any edit of `mechanism.definition`. */
  const onChange = useCallback(() => {
    if (mechanism.isSimulating) {
      report(mechanism.solve());
    } else {
      const issues = mechanism.refresh();
      setLoadError(issues.length ? `The last edit is not valid yet:\n${issues.join('\n')}` : null);
    }
    bump();
  }, [mechanism, bump, report]);

  const setSolverMode = useCallback((next: SolverMode) => {
    setSolverModeState(next);
    if (mechanism.isSimulating) report(mechanism.solve(), next);
  }, [mechanism, report]);

  /** Validates and loads raw definition JSON; returns false on invalid input. */
  const load = useCallback((input: unknown): boolean => {
    const result = safeParseDefinition(input);
    if (!result.success) {
      setLoadError(result.issues.join('\n'));
      return false;
    }
    dropComparator();
    const next = Mechanism.fromDefinition(result.definition);
    const previous = current.current;
    current.current = next;
    setMechanism(next);
    previous.free();
    setComparison(null);
    setLoadError(null);
    setMode('edit');
    setStatus({ state: 'idle' });
    setLoadCount(c => c + 1);
    bump();
    return true;
  }, [bump, dropComparator]);

  const switchMode = useCallback((next: AppMode) => {
    if (next === mode) return;
    dropComparator();
    if (next === 'simulate') {
      // Built from the reference pose, so the reference solver finds its own
      // way to every later pose instead of starting from WiggleSolve's.
      comparator.current = new SolverComparator(mechanism);
      report(mechanism.startSimulation());
    } else {
      mechanism.stopSimulation();
      setStatus({ state: 'idle' });
      setComparison(null);
    }
    setMode(next);
    bump();
  }, [mechanism, mode, bump, report, dropComparator]);

  /** Drives an actuator (simulation mode only) and re-solves. */
  const drive = useCallback((actuatorId: string, value: number) => {
    if (!mechanism.isSimulating) return;
    report(mechanism.drive(actuatorId, value));
    bump();
  }, [mechanism, bump, report]);

  /** Moves a whole actuator group to a fraction of its travel (simulation mode only). */
  const driveGroup = useCallback((group: string, fraction: number) => {
    if (!mechanism.isSimulating) return;
    report(mechanism.driveGroup(group, fraction));
    bump();
  }, [mechanism, bump, report]);

  // ── Poses ────────────────────────────────────────────────────────────────
  const capturePose = useCallback(() => {
    mechanism.capturePose();
    bump();
  }, [mechanism, bump]);

  const renamePose = useCallback((from: string, to: string) => {
    const ok = mechanism.renamePose(from, to);
    bump();
    return ok;
  }, [mechanism, bump]);

  const removePose = useCallback((name: string) => {
    mechanism.removePose(name);
    bump();
  }, [mechanism, bump]);

  /** Moves every actuator between two poses with one control (simulation only). */
  const blendPoses = useCallback((from: string, to: string, t: number) => {
    if (!mechanism.isSimulating) return;
    report(mechanism.blendPoses(from, to, t));
    bump();
  }, [mechanism, bump, report]);

  const dismissLoadError = useCallback(() => setLoadError(null), []);
  const reportLoadError = useCallback((message: string) => setLoadError(message), []);

  return {
    mechanism, version, loadCount, mode, status, loadError, dismissLoadError, reportLoadError,
    onChange, load, switchMode, drive, driveGroup, solverMode, setSolverMode, comparison,
    capturePose, renamePose, removePose, blendPoses,
  };
}
