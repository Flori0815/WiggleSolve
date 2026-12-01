import * as THREE from 'three';
import type { KinematicSystem, Matrix4x4, MeshVisual, SolverComparison } from '@wigglesolve/core';

export const BODY_COLORS = ['#38bdf8', '#fb923c', '#4ade80', '#f472b6', '#a78bfa', '#facc15', '#34d399', '#f87171'];

export const positionOf = (m: Matrix4x4) => {
  const [x, y, z] = m.getTranslation();
  return new THREE.Vector3(x, y, z);
};

/** Bounding sphere of all nodes and meshes, used for camera framing and gizmo sizing. */
export function boundsOf(system: KinematicSystem): THREE.Sphere {
  const points = [...system.nodes.values()].map(n => positionOf(n.absoluteTransform));
  for (const body of system.bodies.values()) {
    const m = new THREE.Matrix4().fromArray(Array.from(body.transform.elements));
    for (const visual of body.visuals) {
      for (let i = 0; i < visual.vertices.length; i += 3) {
        points.push(new THREE.Vector3(visual.vertices[i], visual.vertices[i + 1], visual.vertices[i + 2]).applyMatrix4(m));
      }
    }
  }
  const sphere = new THREE.Sphere();
  if (points.length === 0) return new THREE.Sphere(new THREE.Vector3(), 1);
  sphere.setFromPoints(points);
  sphere.radius = Math.max(sphere.radius, 0.25);
  return sphere;
}

// Geometry is built once per visual object, not on every render.
const geometryCache = new WeakMap<MeshVisual, THREE.BufferGeometry>();

export function geometryOf(visual: MeshVisual): THREE.BufferGeometry {
  let geometry = geometryCache.get(visual);
  if (!geometry) {
    geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(visual.vertices, 3));
    geometry.setIndex(visual.indices);
    geometry.computeVertexNormals();
    geometryCache.set(visual, geometry);
  }
  return geometry;
}

/**
 * World frames of bodies and nodes for one solution. The renderers draw
 * whichever pose they are given: WiggleSolve's own or the reference solver's.
 */
export interface PoseView {
  body(id: string): THREE.Matrix4;
  node(id: string): THREE.Matrix4;
}

const toThree = (m: Matrix4x4) => new THREE.Matrix4().fromArray(Array.from(m.elements));

/** The pose WiggleSolve's system is in. */
export function systemPose(system: KinematicSystem): PoseView {
  return {
    body: id => toThree(system.bodies.get(id)!.transform),
    node: id => toThree(system.nodes.get(id)!.absoluteTransform),
  };
}

/** The reference solver's pose; bodies it does not place keep WiggleSolve's. */
export function solutionPose(system: KinematicSystem, solution: SolverComparison['solution']): PoseView {
  const body = (id: string) => {
    const placed = solution.bodies.get(id);
    return placed ? new THREE.Matrix4().fromArray(placed) : toThree(system.bodies.get(id)!.transform);
  };
  return {
    body,
    node: id => {
      const owner = system.findBodyOfNode(id);
      return owner ? body(owner.id).multiply(toThree(system.nodes.get(id)!.localTransform)) : toThree(system.nodes.get(id)!.absoluteTransform);
    },
  };
}

export const originOf = (m: THREE.Matrix4) => new THREE.Vector3().setFromMatrixPosition(m);
