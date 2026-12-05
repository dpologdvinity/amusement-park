/**
 * @file pov.test.ts
 * @brief The POV camera: heartline point + 0.40 m to the rider's left, looking along the
 *        tangent with the car's up as up, in Three.js axes.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { povPose } from '../src/camera/pov';
import { toThree } from '../src/scene/coords';
import type { CarPose } from '../src/sim/snapshot';

/** Expect two vectors to be equal within 1e-12 per component. */
function expectVec(actual: THREE.Vector3, expected: THREE.Vector3): void {
  expect(actual.x).toBeCloseTo(expected.x, 12);
  expect(actual.y).toBeCloseTo(expected.y, 12);
  expect(actual.z).toBeCloseTo(expected.z, 12);
}

describe('povPose', () => {
  const lead: CarPose = { pos: [0, 0, 0], tangent: [1, 0, 0], up: [0, 0, 1] };

  it('sits 0.40 m to the left of the heartline point (left = up x tangent = +y)', () => {
    expectVec(povPose(lead).position, toThree(0, 0.4, 0));
  });

  it('looks along the tangent with up as up', () => {
    const { quaternion } = povPose(lead);
    const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(quaternion);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(quaternion);
    expectVec(forward, toThree(1, 0, 0));
    expectVec(up, toThree(0, 0, 1));
  });

  it('is a proper rotation (unit quaternion, camera right = -left)', () => {
    const { quaternion } = povPose(lead);
    expect(quaternion.length()).toBeCloseTo(1, 12);
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(quaternion);
    expectVec(right, toThree(0, -1, 0));
  });

  it('follows a banked, climbing pose', () => {
    const tangent: [number, number, number] = [0.6, 0, 0.8];
    // Up rolled 30 degrees about the tangent from the pitch-normal (-0.8, 0, 0.6).
    const c = Math.cos(Math.PI / 6);
    const s = Math.sin(Math.PI / 6);
    const up: [number, number, number] = [-0.8 * c, s, 0.6 * c];
    const pose: CarPose = { pos: [10, 20, 30], tangent, up };
    const { position, quaternion } = povPose(pose);
    const t = new THREE.Vector3(...tangent);
    const u = new THREE.Vector3(...up);
    const left = u.clone().cross(t);
    expectVec(position, toThree(10 + 0.4 * left.x, 20 + 0.4 * left.y, 30 + 0.4 * left.z));
    expectVec(new THREE.Vector3(0, 0, -1).applyQuaternion(quaternion), toThree(...tangent));
    expectVec(new THREE.Vector3(0, 1, 0).applyQuaternion(quaternion), toThree(...up));
  });
});
