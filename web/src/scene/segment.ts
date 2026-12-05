/**
 * @file segment.ts
 * @brief Instancing helpers: a unit cylinder and the matrix that stretches it between two points,
 *        so thousands of struts and columns can share one draw call.
 */
import * as THREE from 'three';

const Y_AXIS = new THREE.Vector3(0, 1, 0);

/** A cylinder of radius 1 and length 1 along +y, centred at the origin. Scale it per instance. */
export function unitCylinder(radialSegments: number): THREE.CylinderGeometry {
  return new THREE.CylinderGeometry(1, 1, 1, radialSegments, 1, false);
}

/**
 * Matrix mapping a unit cylinder (radius 1, length 1, along +y) onto the segment a -> b with the
 * given radius. A zero-length segment gets a zero scale (invisible) instead of NaNs.
 */
export function segmentMatrix(
  a: THREE.Vector3,
  b: THREE.Vector3,
  radius: number,
  target: THREE.Matrix4 = new THREE.Matrix4(),
): THREE.Matrix4 {
  const direction = new THREE.Vector3().subVectors(b, a);
  const length = direction.length();
  if (length < 1e-9) {
    return target.makeScale(0, 0, 0);
  }
  const quaternion = new THREE.Quaternion().setFromUnitVectors(
    Y_AXIS,
    direction.divideScalar(length),
  );
  const centre = new THREE.Vector3().addVectors(a, b).multiplyScalar(0.5);
  return target.compose(centre, quaternion, new THREE.Vector3(radius, length, radius));
}
