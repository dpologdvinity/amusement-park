/**
 * @file coords.ts
 * @brief The single sim -> Three.js coordinate mapping.
 *
 * The simulator uses x = east, y = north, z = up (metres). Three.js is y-up, so
 * `three = (x, z, -y)`. This proper rotation (determinant +1, so no mirroring) is the only place
 * the conversion happens: every other scene module calls `toThree`.
 */
import * as THREE from 'three';

/** Convert a sim-space point or direction to Three.js space. */
export function toThree(x: number, y: number, z: number): THREE.Vector3 {
  return new THREE.Vector3(x, z, -y);
}

/** Cross product of two sim-space vectors. */
function cross(
  a: readonly [number, number, number],
  b: readonly [number, number, number],
): THREE.Vector3 {
  return new THREE.Vector3(
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  );
}

/**
 * The rider's left in Three.js axes for a car with the given sim-space tangent and up: the sim
 * vector `up x tangent`, converted. Not normalised unless the inputs are orthonormal.
 */
export function leftOf(
  tangent: readonly [number, number, number],
  up: readonly [number, number, number],
): THREE.Vector3 {
  const left = cross(up, tangent);
  return toThree(left.x, left.y, left.z);
}

/**
 * Orientation of a car frame whose local +x is the rider's left, +y is up and +z is the tangent
 * (forward). `left, up, tangent` is right-handed because left = up x tangent, so this is a proper
 * rotation. Inputs are sim-space and are re-orthogonalised against `up`.
 */
export function carQuaternion(
  tangent: readonly [number, number, number],
  up: readonly [number, number, number],
): THREE.Quaternion {
  const upV = toThree(...up).normalize();
  const left = leftOf(tangent, up).normalize();
  const forward = new THREE.Vector3().crossVectors(left, upV).normalize();
  const basis = new THREE.Matrix4().makeBasis(left, upV, forward);
  return new THREE.Quaternion().setFromRotationMatrix(basis);
}
