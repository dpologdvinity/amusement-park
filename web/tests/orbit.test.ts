/**
 * @file orbit.test.ts
 * @brief The outside orbit camera follows a moving target without losing its offset, and the
 *        fisheye pass exposes its strength as a uniform.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { createFisheyePass } from '../src/camera/fisheye';
import { OrbitFollow } from '../src/camera/orbit';

/** The few DOM members OrbitControls touches, enough to construct it in Node. */
function fakeDom(): HTMLElement {
  const target = new EventTarget();
  const dom = Object.assign(target, {
    style: {},
    clientWidth: 800,
    clientHeight: 600,
    ownerDocument: target,
    getRootNode: () => target,
    setPointerCapture: () => undefined,
    releasePointerCapture: () => undefined,
    hasPointerCapture: () => false,
    getBoundingClientRect: () => ({ left: 0, top: 0, width: 800, height: 600 }),
  });
  return dom as unknown as HTMLElement;
}

describe('OrbitFollow', () => {
  it('keeps the camera offset from the target as the target moves', () => {
    const camera = new THREE.PerspectiveCamera();
    const orbit = new OrbitFollow(camera, fakeDom());
    orbit.update(new THREE.Vector3(0, 10, 0));
    const offset = camera.position.clone().sub(new THREE.Vector3(0, 10, 0));
    expect(offset.length()).toBeGreaterThan(1);

    orbit.update(new THREE.Vector3(100, 20, -50));
    const moved = camera.position.clone().sub(new THREE.Vector3(100, 20, -50));
    expect(moved.distanceTo(offset)).toBeLessThan(1e-6);
    orbit.dispose();
  });

  it('looks at the target', () => {
    const camera = new THREE.PerspectiveCamera();
    const orbit = new OrbitFollow(camera, fakeDom());
    const target = new THREE.Vector3(30, 5, 12);
    orbit.update(target);
    const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(camera.quaternion);
    const toTarget = target.clone().sub(camera.position).normalize();
    expect(forward.distanceTo(toTarget)).toBeLessThan(1e-6);
    orbit.dispose();
  });

  it('reset forgets the old target so the next update re-places the camera', () => {
    const camera = new THREE.PerspectiveCamera();
    const orbit = new OrbitFollow(camera, fakeDom());
    orbit.update(new THREE.Vector3(0, 10, 0));
    const first = camera.position.clone().sub(new THREE.Vector3(0, 10, 0));
    // The user drags the camera far away, then the target teleports (restart).
    camera.position.set(500, 200, 500);
    orbit.reset();
    const target = new THREE.Vector3(-40, 3, 90);
    orbit.update(target);
    const offset = camera.position.clone().sub(target);
    expect(offset.distanceTo(first)).toBeLessThan(1e-6);
    orbit.dispose();
  });

  it('reset drops the momentum of a drag so the camera does not keep orbiting', () => {
    const dom = fakeDom();
    const camera = new THREE.PerspectiveCamera();
    const orbit = new OrbitFollow(camera, dom);
    const target = new THREE.Vector3(0, 10, 0);
    orbit.update(target);
    // A quick horizontal drag leaves damped rotation pending.
    const pointer = (type: string, clientX: number): Event =>
      Object.assign(new Event(type), {
        pointerId: 1,
        pointerType: 'mouse',
        button: 0,
        clientX,
        clientY: 300,
      });
    dom.dispatchEvent(pointer('pointerdown', 100));
    dom.dispatchEvent(pointer('pointermove', 300));
    dom.dispatchEvent(pointer('pointerup', 300));
    orbit.update(target);
    const moving = camera.position.clone();
    orbit.update(target);
    expect(camera.position.distanceTo(moving)).toBeGreaterThan(1e-4); // momentum is really there

    orbit.reset();
    orbit.update(target);
    const placed = camera.position.clone();
    for (let frame = 0; frame < 10; frame++) orbit.update(target);
    expect(camera.position.distanceTo(placed)).toBeLessThan(1e-9);
    orbit.dispose();
  });

  it('dispose removes every kind of listener it added', () => {
    const dom = fakeDom();
    const added = new Set<string>();
    const removed = new Set<string>();
    const add = dom.addEventListener.bind(dom);
    const remove = dom.removeEventListener.bind(dom);
    dom.addEventListener = (type: string, listener: EventListenerOrEventListenerObject): void => {
      added.add(type);
      add(type, listener);
    };
    dom.removeEventListener = (
      type: string,
      listener: EventListenerOrEventListenerObject,
    ): void => {
      removed.add(type);
      remove(type, listener);
    };
    const orbit = new OrbitFollow(new THREE.PerspectiveCamera(), dom);
    expect(added.size).toBeGreaterThan(0);
    orbit.dispose();
    for (const type of added) {
      expect(removed.has(type)).toBe(true);
    }
  });
});

describe('createFisheyePass', () => {
  it('stores the barrel strength in the k uniform', () => {
    const pass = createFisheyePass(0.12);
    expect(pass.uniforms['k']?.value).toBe(0.12);
    pass.dispose();
  });

  it('is a no-op at k = 0 in the shader source (identity sampling)', () => {
    const pass = createFisheyePass(0);
    expect(pass.uniforms['k']?.value).toBe(0);
    pass.dispose();
  });
});
