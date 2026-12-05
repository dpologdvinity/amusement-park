/**
 * @file fov.test.ts
 * @brief The 110 degree horizontal field of view must hold at every aspect ratio, including after
 *        a window resize (Review Focus 4).
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { resizeCamera, verticalFovDeg } from '../src/camera/fov';

const RAD = Math.PI / 180;

/** Horizontal FOV (degrees) implied by a perspective camera's vertical FOV and aspect. */
function horizontalFovDeg(camera: THREE.PerspectiveCamera): number {
  return (2 * Math.atan(Math.tan((camera.fov * RAD) / 2) * camera.aspect)) / RAD;
}

describe('verticalFovDeg', () => {
  it('is the horizontal FOV when the aspect is 1', () => {
    expect(verticalFovDeg(110, 1)).toBeCloseTo(110, 9);
  });

  it('gives about 77.55 degrees at 16:9 (R-M3b)', () => {
    expect(verticalFovDeg(110, 16 / 9)).toBeCloseTo(77.55, 1);
  });

  it('matches 2*atan(tan(h/2)/aspect)', () => {
    expect(verticalFovDeg(110, 2)).toBeCloseTo((2 * Math.atan(Math.tan(55 * RAD) / 2)) / RAD, 12);
  });

  it('rejects a non-positive aspect', () => {
    expect(() => verticalFovDeg(110, 0)).toThrow();
    expect(() => verticalFovDeg(110, Number.NaN)).toThrow();
  });
});

describe('resizeCamera', () => {
  it('keeps the horizontal FOV at 110 for a portrait window', () => {
    const camera = new THREE.PerspectiveCamera();
    resizeCamera(camera, 800, 1200, 110);
    expect(camera.aspect).toBeCloseTo(2 / 3, 12);
    expect(horizontalFovDeg(camera)).toBeCloseTo(110, 9);
  });

  it('recomputes on every resize and updates the projection matrix', () => {
    const camera = new THREE.PerspectiveCamera();
    for (const [w, h] of [
      [1280, 720],
      [300, 900],
      [2560, 600],
    ] as const) {
      resizeCamera(camera, w, h, 110);
      expect(camera.aspect).toBeCloseTo(w / h, 12);
      expect(horizontalFovDeg(camera)).toBeCloseTo(110, 9);
      // projectionMatrix[0] = 1 / (aspect * tan(fovY/2)) = 1 / tan(hfov/2)
      expect(camera.projectionMatrix.elements[0]).toBeCloseTo(1 / Math.tan(55 * RAD), 9);
    }
  });

  it('rejects a zero-sized canvas', () => {
    const camera = new THREE.PerspectiveCamera();
    expect(() => resizeCamera(camera, 0, 720, 110)).toThrow();
    expect(() => resizeCamera(camera, 1280, 0, 110)).toThrow();
  });
});
