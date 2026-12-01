import { useEffect, useRef, useState } from 'react';
import { Mechanism } from '@wigglesolve/core';

type Props = {
  mechanism: Mechanism;
  onCapture: () => void;
  onRename: (from: string, to: string) => boolean;
  onRemove: (name: string) => void;
  onBlend: (from: string, to: string, t: number) => void;
};

const NEUTRAL = Mechanism.NEUTRAL_POSE;
const PLAY_MS = 2000;

/**
 * Saved poses and one slider that moves every actuator from one pose to
 * another. "Play" runs the transition.
 */
export const PosePanel = ({ mechanism, onCapture, onRename, onRemove, onBlend }: Props) => {
  const names = mechanism.poses.map(p => p.name);
  const [from, setFrom] = useState(NEUTRAL);
  const [to, setTo] = useState(names[0] ?? NEUTRAL);
  const [t, setT] = useState(0);
  const [playing, setPlaying] = useState(false);
  const frame = useRef<number | null>(null);
  const playFrom = useRef(0);
  const options = [NEUTRAL, ...names];
  // Follow renamed / removed poses.
  const fromValid = options.includes(from) ? from : NEUTRAL;
  const toValid = options.includes(to) ? to : (names[0] ?? NEUTRAL);

  const blend = (value: number) => {
    setT(value);
    onBlend(fromValid, toValid, value);
  };
  // The animation reads the latest blend through a ref, so it is not restarted on every frame.
  const blendRef = useRef(blend);
  blendRef.current = blend;

  useEffect(() => {
    if (!playing) return;
    const start = performance.now() - playFrom.current * PLAY_MS;
    const step = (now: number) => {
      const value = Math.min(1, (now - start) / PLAY_MS);
      blendRef.current(value);
      if (value < 1) frame.current = requestAnimationFrame(step);
      else setPlaying(false);
    };
    frame.current = requestAnimationFrame(step);
    return () => { if (frame.current !== null) cancelAnimationFrame(frame.current); };
  }, [playing]);

  return (
    <section className="section poses">
      <header className="section-header">
        <h3>Poses<span className="count">{names.length}</span></h3>
        <button className="btn-link" onClick={onCapture}>+ Save current pose</button>
      </header>
      {names.length === 0 && (
        <p className="empty-state">Set the drives, then save the pose. A saved pose can be reached with one slider below.</p>
      )}
      {names.map(name => (
        <div key={name} className="pose-row">
          <input
            aria-label={`Pose name ${name}`}
            defaultValue={name}
            onBlur={e => { if (e.target.value !== name && !onRename(name, e.target.value)) e.target.value = name; }}
            onKeyDown={e => { if (e.key === 'Enter') e.currentTarget.blur(); }}
          />
          <button className="btn" onClick={() => { setFrom(NEUTRAL); setTo(name); setT(0); }}>Select</button>
          <button className="btn-icon btn-delete" aria-label={`Delete pose ${name}`} onClick={() => onRemove(name)}>×</button>
        </div>
      ))}

      <div className="pose-transition">
        <div className="row">
          <label className="select-field">
            <span className="field-label">From</span>
            <select value={fromValid} onChange={e => { setFrom(e.target.value); setT(0); }}>
              {options.map(o => <option key={o} value={o}>{o}</option>)}
            </select>
          </label>
          <button className="btn-icon swap" aria-label="Swap poses" title="Swap" onClick={() => { setFrom(toValid); setTo(fromValid); setT(1 - t); }}>⇄</button>
          <label className="select-field">
            <span className="field-label">To</span>
            <select value={toValid} onChange={e => { setTo(e.target.value); setT(0); }}>
              {options.map(o => <option key={o} value={o}>{o}</option>)}
            </select>
          </label>
        </div>
        <div className="drive-header">
          <span className="drive-name">Transition</span>
          <span className="muted">{Math.round(t * 100)} %</span>
        </div>
        <input
          type="range"
          aria-label="Pose transition"
          min={0}
          max={1}
          step="any"
          value={t}
          onChange={e => { setPlaying(false); blend(parseFloat(e.target.value)); }}
        />
        <div className="row">
          <button className="btn btn-primary" disabled={playing} onClick={() => { playFrom.current = t >= 1 ? 0 : t; setPlaying(true); }}>
            ▶ Play
          </button>
          <button className="btn" onClick={() => { setPlaying(false); blend(0); }}>Back to “{fromValid}”</button>
        </div>
      </div>
    </section>
  );
};
