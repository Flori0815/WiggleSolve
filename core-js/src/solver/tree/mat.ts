/** Double-precision column-major 4×4 rigid transforms for the tree solver. */
export type M4 = number[];
export type V3 = [number, number, number];

export const identity = (): M4 => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];

export function mul(a: M4, b: M4): M4 {
  const out = new Array<number>(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
    }
  }
  return out;
}

/** Inverse of a rigid transform: [Rᵀ, −Rᵀt]. */
export function invertRigid(m: M4): M4 {
  const [t0, t1, t2] = [m[12], m[13], m[14]];
  return [
    m[0], m[4], m[8], 0,
    m[1], m[5], m[9], 0,
    m[2], m[6], m[10], 0,
    -(m[0] * t0 + m[1] * t1 + m[2] * t2),
    -(m[4] * t0 + m[5] * t1 + m[6] * t2),
    -(m[8] * t0 + m[9] * t1 + m[10] * t2),
    1,
  ];
}

/** Rotation of `angle` about a unit `axis` (Rodrigues). */
export function rotation(axis: V3, angle: number): M4 {
  const [x, y, z] = axis;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    t * x * x + c, t * x * y + s * z, t * x * z - s * y, 0,
    t * x * y - s * z, t * y * y + c, t * y * z + s * x, 0,
    t * x * z + s * y, t * y * z - s * x, t * z * z + c, 0,
    0, 0, 0, 1,
  ];
}

export const translation = ([x, y, z]: V3): M4 => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];

export const position = (m: M4): V3 => [m[12], m[13], m[14]];

export function normalize(v: V3): V3 {
  const l = Math.hypot(...v) || 1;
  return [v[0] / l, v[1] / l, v[2] / l];
}
