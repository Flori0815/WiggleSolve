import * as THREE from 'three';
import type { RigidBody } from '@wigglesolve/core';
import { geometryOf } from './scene';

type Props = { body: RigidBody; color: string };

/** Renders a body's representation meshes in its current pose. */
export const MeshVisuals = ({ body, color }: Props) => {
  const matrix = new THREE.Matrix4().fromArray(Array.from(body.transform.elements));
  return (
    <group matrix={matrix} matrixAutoUpdate={false}>
      {body.visuals.map((visual, i) => {
        const opacity = visual.opacity ?? 1;
        return (
          <mesh key={i} geometry={geometryOf(visual)}>
            <meshStandardMaterial
              color={visual.color ?? color}
              transparent={opacity < 1}
              opacity={opacity}
              side={THREE.DoubleSide}
              metalness={0.2}
              roughness={0.6}
              flatShading
            />
          </mesh>
        );
      })}
    </group>
  );
};
