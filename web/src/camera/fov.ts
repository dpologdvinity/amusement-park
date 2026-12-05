/**
 * @file fov.ts
 * @brief Field-of-view helpers. The ride camera keeps a fixed HORIZONTAL FOV (110 degrees, spec
 *        6.4) at every window shape, so the vertical FOV is derived from the aspect ratio.
 */
import type * as THREE from 'three';

const DEG = Math.PI / 180;

/** Horizontal FOV of the POV camera (degrees). */
export const HORIZONTAL_FOV_DEG = 110;

/**
 * Vertical FOV (degrees) giving the requested horizontal FOV at `aspect` (width / height):
 * `2 * atan(tan(h / 2) / aspect)`.
 * @throws Error if `aspect` is not a positive finite number.
 */
export function verticalFovDeg(horizontalDeg: number, aspect: number): number {
  if (!Number.isFinite(aspect) || aspect <= 0) {
    throw new Error(`aspect must be a positive finite number, got ${aspect}`);
  }
  return (2 * Math.atan(Math.tan((horizontalDeg * DEG) / 2) / aspect)) / DEG;
}

/**
 * Fit `camera` to a canvas of `widthPx` x `heightPx` pixels, holding the horizontal FOV at
 * `horizontalFovDeg`. Updates `aspect`, `fov` and the projection matrix; resizing the renderer is
 * the caller's job.
 * @throws Error if either dimension is not positive.
 */
export function resizeCamera(
  camera: THREE.PerspectiveCamera,
  widthPx: number,
  heightPx: number,
  horizontalFovDeg: number,
): void {
  if (!(widthPx > 0) || !(heightPx > 0)) {
    throw new Error(`canvas size must be positive, got ${widthPx}x${heightPx}`);
  }
  camera.aspect = widthPx / heightPx;
  camera.fov = verticalFovDeg(horizontalFovDeg, camera.aspect);
  camera.updateProjectionMatrix();
}
