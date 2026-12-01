import { getTranslation, IDENTITY_MAT16, withTranslation } from '@wigglesolve/core';
import type { Mechanism } from '@wigglesolve/core';
import { useState } from 'react';
import { useExpanded } from '../../hooks/useExpanded';
import { Card } from '../common/Card';
import { InlineIdInput } from '../common/InlineIdInput';
import { Section } from '../common/Section';
import { Vec3Field } from '../common/fields';
import { NodeEditor } from './NodeEditor';
import { VisualsEditor } from './VisualsEditor';

type Props = { mechanism: Mechanism; onChange: () => void };

/** Bodies with their nodes, and fixed points; edits the definition. */
export const ElementsEditor = ({ mechanism, onChange }: Props) => {
  const { system: def } = mechanism.definition;
  const { isCollapsed, toggle, expand } = useExpanded();
  const [addingNodeTo, setAddingNodeTo] = useState<string | null>(null);
  const nodeIds = [...def.bodies.flatMap(b => b.nodes.map(n => n.id)), ...def.globalNodes.map(n => n.id)];

  const addNode = (id: string, bodyId?: string) => {
    const error = mechanism.validateNewId('node', id);
    if (error) return error;
    mechanism.addNode(id, bodyId);
    expand(id);
    onChange();
    return null;
  };
  const removeNode = (id: string) => { mechanism.removeNode(id); onChange(); };

  return (
    <>
      <Section
        title="Bodies"
        count={def.bodies.length}
        addLabel="Add body"
        empty="A body groups nodes that move together as one rigid part."
        onAdd={id => {
          const error = mechanism.validateNewId('body', id);
          if (error) return error;
          mechanism.addBody(id);
          expand(`body:${id}`);
          onChange();
          return null;
        }}
      >
        {def.bodies.map(body => (
          <Card
            key={body.id}
            accent="body"
            title={body.id}
            subtitle={`${body.nodes.length} node${body.nodes.length === 1 ? '' : 's'}`}
            collapsed={isCollapsed(`body:${body.id}`)}
            onToggle={() => toggle(`body:${body.id}`)}
            onDelete={() => { mechanism.removeBody(body.id); onChange(); }}
            deleteLabel={`Delete body ${body.id} and its nodes`}
          >
            <Vec3Field
              label="Body origin (world)"
              value={getTranslation(body.transform ?? IDENTITY_MAT16)}
              onChange={p => { body.transform = withTranslation(body.transform ?? IDENTITY_MAT16, p); onChange(); }}
            />
            <VisualsEditor body={body} onChange={onChange} />
            <div className="subsection-header">
              <span className="field-label">Nodes</span>
              <button className="btn-link" onClick={() => setAddingNodeTo(body.id)}>+ Add node</button>
            </div>
            {addingNodeTo === body.id && (
              <InlineIdInput
                placeholder="Node id"
                onCancel={() => setAddingNodeTo(null)}
                onSubmit={id => {
                  const error = addNode(id, body.id);
                  if (!error) setAddingNodeTo(null);
                  return error;
                }}
              />
            )}
            {body.nodes.map(node => (
              <Card
                key={node.id}
                accent="node"
                title={node.id}
                collapsed={isCollapsed(node.id)}
                onToggle={() => toggle(node.id)}
                onDelete={() => removeNode(node.id)}
                deleteLabel={`Delete node ${node.id}`}
              >
                <NodeEditor node={node} otherNodes={nodeIds.filter(id => id !== node.id)} onChange={onChange} />
              </Card>
            ))}
          </Card>
        ))}
      </Section>

      <Section
        title="Fixed points"
        count={def.globalNodes.length}
        addLabel="Add fixed point"
        empty="Fixed points are world-space frames, e.g. targets or ground anchors."
        onAdd={id => addNode(id)}
      >
        {def.globalNodes.map(node => (
          <Card
            key={node.id}
            accent="node"
            title={node.id}
            collapsed={isCollapsed(node.id)}
            onToggle={() => toggle(node.id)}
            onDelete={() => removeNode(node.id)}
            deleteLabel={`Delete fixed point ${node.id}`}
          >
            <NodeEditor node={node} otherNodes={nodeIds.filter(id => id !== node.id)} onChange={onChange} />
          </Card>
        ))}
      </Section>
    </>
  );
};
