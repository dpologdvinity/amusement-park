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
