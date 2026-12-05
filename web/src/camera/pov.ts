/**
 * @file pov.ts
 * @brief The first-person ride camera (spec 6.4): mounted at the lead car's front-row left seat,
 *        `H + 0.40 m * left`, looking along the track tangent with the car's up as up. It is
 *        rigidly attached to the car, with no smoothing, so every bump and roll reaches the view.
 */
import * as THREE from 'three';
import { carQuaternion, leftOf, toThree } from '../scene/coords';
import type { CarPose } from '../sim/snapshot';

/** Lateral offset of the left seat's eye from the heartline point (m). */
export const POV_LEFT_OFFSET = 0.4;

/** Camera position and orientation in Three.js axes. */
export interface PovPose {
  position: THREE.Vector3;
  quaternion: THREE.Quaternion;
}

/** Turn the car frame (+z forward) into a camera frame (a camera looks down -z). */
const FACE_FORWARD = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI);

/** The POV camera pose for the lead car's heartline pose (sim coordinates in, Three.js out). */
export function povPose(lead: CarPose): PovPose {
  const position = toThree(...lead.pos).addScaledVector(
    leftOf(lead.tangent, lead.up).normalize(),
    POV_LEFT_OFFSET,
  );
  const quaternion = carQuaternion(lead.tangent, lead.up).multiply(FACE_FORWARD);
  return { position, quaternion };
}
