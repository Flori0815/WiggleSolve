import { useCallback, useMemo, useRef, useState } from 'react';
import { Mechanism, safeParseDefinition, SolverComparator } from '@wigglesolve/core';
import type { SolveResult, SolverComparison } from '@wigglesolve/core';

export type AppMode = 'edit' | 'simulate';
export type SolverStatus =
  | { state: 'idle' }
  | { state: 'converged' }
  | { state: 'timeout'; jointsAtLimit: string[] }
  | { state: 'error'; message: string };

const toStatus = (r: SolveResult): SolverStatus => {
  if (r.error) return { state: 'error', message: r.error };
  return r.converged ? { state: 'converged' } : { state: 'timeout', jointsAtLimit: r.jointsAtLimit ?? [] };
};

/**
 * Owns the single {@link Mechanism} instance of the app and exposes it to React.
 * Components mutate the mechanism through its API and then call `onChange`,
 * which bumps `version` so memoised views recompute.
 */
export function useMechanism() {
  const mechanism = useMemo(() => new Mechanism(), []);
  const [version, setVersion] = useState(0);
  const [mode, setMode] = useState<AppMode>('edit');
  const [status, setStatus] = useState<SolverStatus>({ state: 'idle' });
  const [loadError, setLoadError] = useState<string | null>(null);
  /** Increments on every load so the viewport can re-frame the camera. */
  const [loadCount, setLoadCount] = useState(0);

  /** Compare every solve with the independent reference solver (simulation only). */
  const [compareEnabled, setCompareEnabled] = useState(false);
  const [comparison, setComparison] = useState<SolverComparison | null>(null);
  const comparator = useRef<SolverComparator | null>(null);

  const bump = useCallback(() => setVersion(v => v + 1), []);

  /** Records a solve: status, and the comparison with the reference solver when enabled. */
  const report = useCallback((result: SolveResult, compare = compareEnabled) => {
    setStatus(toStatus(result));
    if (compare && mechanism.isSimulating) {
      comparator.current ??= new SolverComparator(mechanism);
      setComparison(comparator.current.update(result));
    } else {
      setComparison(null);
    }
  }, [mechanism, compareEnabled]);

  /** Call after any edit to the mechanism. */
  const onChange = useCallback(() => {
    mechanism.refresh();
    if (mechanism.isSimulating) report(mechanism.solve());
    bump();
  }, [mechanism, bump, report]);

  const toggleCompare = useCallback((on: boolean) => {
    setCompareEnabled(on);
    comparator.current = null;
    if (mechanism.isSimulating) report(mechanism.solve(), on);
  }, [mechanism, report]);

  /** Validates and loads raw definition JSON; returns false on invalid input. */
  const load = useCallback((input: unknown): boolean => {
    const result = safeParseDefinition(input);
    if (!result.success) {
      setLoadError(result.issues.join('\n'));
      return false;
    }
    mechanism.load(result.definition);
    comparator.current = null;
    setComparison(null);
    setLoadError(null);
    setMode('edit');
    setStatus({ state: 'idle' });
    setLoadCount(c => c + 1);
    bump();
    return true;
  }, [mechanism, bump]);

  const switchMode = useCallback((next: AppMode) => {
    if (next === mode) return;
    comparator.current = null;
    if (next === 'simulate') {
      report(mechanism.startSimulation());
    } else {
      mechanism.stopSimulation();
      setStatus({ state: 'idle' });
      setComparison(null);
    }
    setMode(next);
    bump();
  }, [mechanism, mode, bump, report]);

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

  const dismissLoadError = useCallback(() => setLoadError(null), []);
  const reportLoadError = useCallback((message: string) => setLoadError(message), []);

  return {
    mechanism, version, loadCount, mode, status, loadError, dismissLoadError, reportLoadError,
    onChange, load, switchMode, drive, driveGroup, compareEnabled, toggleCompare, comparison,
  };
}
