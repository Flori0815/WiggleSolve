import { getTranslation, withTranslation } from '@wigglesolve/core';
import type { AxisName, GlobalNodeDef, NodeDef } from '@wigglesolve/core';
import { SelectField, Vec3Field } from '../common/fields';

type Props = {
  /** A body node (frame in the body) or a fixed point (world frame). */
  node: NodeDef | GlobalNodeDef;
  otherNodes: string[];
  onChange: () => void;
};

const AXES: Array<AxisName | ''> = ['', 'x', 'y', 'z'];

export const NodeEditor = ({ node, otherNodes, onChange }: Props) => {
  const isGlobal = 'absoluteTransform' in node;
  const frame = isGlobal ? node.absoluteTransform : node.localTransform;
  const lookAt = isGlobal ? undefined : node.lookAt;

  /** Sets (or clears, when the axis or target is missing) the look-at alignment. */
  const setLookAt = (next: { axis?: AxisName | null; target?: string; rollAxis?: AxisName | null; rollTarget?: string }) => {
    if (isGlobal) return;
    const merged = { axis: lookAt?.axis, target: lookAt?.target, rollAxis: lookAt?.rollAxis, rollTarget: lookAt?.rollTarget, ...next };
    if (merged.axis && merged.target) {
      node.lookAt = { axis: merged.axis, target: merged.target };
      if (merged.rollAxis && merged.rollAxis !== merged.axis) node.lookAt.rollAxis = merged.rollAxis;
      if (merged.rollTarget) node.lookAt.rollTarget = merged.rollTarget;
    } else if (merged.axis || merged.target) {
      // Incomplete: keep the choice visible without applying it.
      node.lookAt = { axis: merged.axis ?? 'x', target: merged.target ?? '' };
    } else {
      delete node.lookAt;
    }
    onChange();
  };

  return (
    <>
      <Vec3Field
        label={isGlobal ? 'World position' : 'Position in body'}
        value={getTranslation(frame)}
        onChange={p => {
          if (isGlobal) node.absoluteTransform = withTranslation(frame, p); else node.localTransform = withTranslation(frame, p);
          onChange();
        }}
      />
      <label className="checkbox-field">
        <input type="checkbox" checked={!!node.anchor} onChange={e => { node.anchor = e.target.checked || undefined; onChange(); }} />
        Show as anchor
      </label>
      {!isGlobal && (
        <fieldset className="group">
          <legend className="field-label">Look-at orientation</legend>
          <div className="row">
            <label className="select-field compact">
              <span className="field-label">Axis</span>
              <select value={lookAt?.axis ?? ''} onChange={e => setLookAt({ axis: (e.target.value || null) as AxisName | null })}>
                {AXES.map(a => <option key={a} value={a}>{a ? a.toUpperCase() : 'off'}</option>)}
              </select>
            </label>
            <SelectField label="points at" value={lookAt?.target ?? ''} options={otherNodes} placeholder="—"
              onChange={v => setLookAt({ target: v })} />
          </div>
          {lookAt?.axis && lookAt.target && (
            <div className="row">
              <label className="select-field compact">
                <span className="field-label">Roll axis</span>
                <select value={lookAt.rollAxis ?? ''} onChange={e => setLookAt({ rollAxis: (e.target.value || null) as AxisName | null })}>
                  {AXES.filter(a => a !== lookAt.axis).map(a => <option key={a} value={a}>{a ? a.toUpperCase() : 'off'}</option>)}
                </select>
              </label>
              <SelectField label="towards" value={lookAt.rollTarget ?? ''} options={otherNodes} placeholder="—"
                onChange={v => setLookAt({ rollTarget: v })} />
            </div>
          )}
        </fieldset>
      )}
    </>
  );
};
