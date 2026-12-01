import * as THREE from 'three';
import type { KinematicSystem, SolverComparison } from '@wigglesolve/core';
import { geometryOf } from './scene';

type Props = { system: KinematicSystem; solution: SolverComparison['solution']; size: number };

const GHOST = '#22d3ee';

/**
 * The reference solver's pose drawn over WiggleSolve's in cyan: body meshes as
 * wireframes (other bodies as rods), nodes as dots, and a line from each of
 * our nodes to its reference position.
 */
export const ReferenceGhost = ({ system, solution, size }: Props) => {
  const r = size * 0.008;
  const deviations: THREE.Vector3[] = [];
  system.nodes.forEach((node, id) => {
    const ref = solution.nodes.get(id);
    if (!ref) return;
    const [x, y, z] = node.absoluteTransform.getTranslation();
    if (Math.hypot(x - ref[0], y - ref[1], z - ref[2]) > size * 1e-4) deviations.push(new THREE.Vector3(x, y, z), new THREE.Vector3(...ref));
  });

  // Bodies without meshes: rods between their reference node positions (as the
  // main renderer draws them; a single node is joined to the body origin).
  const rods: THREE.Vector3[] = [];
  system.bodies.forEach(body => {
    const placed = solution.bodies.get(body.id);
    if (!placed || body.visuals.length > 0) return;
    const pts = [...body.nodes.keys()].map(id => solution.nodes.get(id)).filter(p => p !== undefined).map(p => new THREE.Vector3(...p));
    if (pts.length === 1) pts.unshift(new THREE.Vector3(placed[12], placed[13], placed[14]));
    for (let i = 0; i < pts.length; i++) for (let j = i + 1; j < pts.length; j++) rods.push(pts[i], pts[j]);
  });

  return (
    <>
      {rods.length > 0 && (
        <lineSegments>
          <primitive object={new THREE.BufferGeometry().setFromPoints(rods)} attach="geometry" />
          <lineBasicMaterial color={GHOST} transparent opacity={0.8} />
        </lineSegments>
      )}
      {[...system.bodies.values()].map(body => {
        const placed = solution.bodies.get(body.id);
        if (!placed || body.visuals.length === 0) return null;
        return (
          <group key={body.id} matrix={new THREE.Matrix4().fromArray(placed)} matrixAutoUpdate={false}>
            {body.visuals.map((v, i) => (
              <mesh key={i} geometry={geometryOf(v)}>
                <meshBasicMaterial color={GHOST} wireframe transparent opacity={0.35} />
              </mesh>
            ))}
          </group>
        );
      })}
      {[...solution.nodes].map(([id, p]) => (
        <mesh key={id} position={p}>
          <sphereGeometry args={[r, 8, 8]} />
          <meshBasicMaterial color={GHOST} />
        </mesh>
      ))}
      {deviations.length > 0 && (
        <lineSegments>
          <primitive object={new THREE.BufferGeometry().setFromPoints(deviations)} attach="geometry" />
          <lineBasicMaterial color={GHOST} />
        </lineSegments>
      )}
    </>
  );
};
