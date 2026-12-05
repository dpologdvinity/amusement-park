/**
 * @file orbit.ts
 * @brief The outside camera: OrbitControls whose pivot follows the lead car, so the viewer can
 *        drag to look around the train while it rides. The camera keeps its offset from the
 *        target as the target moves.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

/** Where the camera first appears relative to the target (Three.js axes, metres). */
const INITIAL_OFFSET = new THREE.Vector3(-14, 7, 14);
/** Closest and farthest the viewer may orbit from the train (m). */
const MIN_DISTANCE = 4;
const MAX_DISTANCE = 300;

/** OrbitControls that track a moving target. */
export class OrbitFollow {
  private readonly controls: OrbitControls;
  private placed = false;

  constructor(
    private readonly camera: THREE.PerspectiveCamera,
    dom: HTMLElement,
  ) {
    this.controls = new OrbitControls(camera, dom);
    this.controls.enableDamping = true;
    this.controls.enablePan = false;
    this.controls.minDistance = MIN_DISTANCE;
    this.controls.maxDistance = MAX_DISTANCE;
  }

  /**
   * Move the pivot to `target` (Three.js axes, e.g. the lead car), carrying the camera by the
   * same displacement so the viewing offset is unchanged, then apply user input.
   */
  update(target: THREE.Vector3): void {
    if (this.placed) {
      this.camera.position.add(target).sub(this.controls.target);
    } else {
      this.camera.position.copy(target).add(INITIAL_OFFSET);
      this.placed = true;
    }
    this.controls.target.copy(target);
    this.controls.update();
  }

  /**
   * Forget the previous target. The next `update` re-places the camera at the initial offset from
   * the new target, so a stale target (from before a camera switch or a restart) cannot make the
   * view jump.
   */
  reset(): void {
    this.placed = false;
  }

  /** Remove the controls' DOM listeners. */
  dispose(): void {
    this.controls.dispose();
  }
}
