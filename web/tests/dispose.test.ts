/**
 * @file dispose.test.ts
 * @brief `disposeObject` frees every geometry and material under a root exactly once, including
 *        shared resources, material arrays and instanced meshes.
 */
import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import { disposeObject } from '../src/scene/dispose';

describe('disposeObject', () => {
  it('disposes shared geometries and materials once, and material arrays and instances', () => {
    const shared = new THREE.BoxGeometry(1, 1, 1);
    const own = new THREE.SphereGeometry(1);
    const steel = new THREE.MeshStandardMaterial();
    const basic = new THREE.MeshBasicMaterial();
    const texture = new THREE.Texture();
    const textured = new THREE.MeshStandardMaterial({ map: texture });

    const root = new THREE.Group();
    const nested = new THREE.Group();
    root.add(new THREE.Mesh(shared, steel), nested);
    nested.add(new THREE.Mesh(shared, steel)); // same geometry and material again
    nested.add(new THREE.Mesh(own, [basic, textured])); // a material array
    const instanced = new THREE.InstancedMesh(shared, basic, 4);
    root.add(instanced);

    const spies = {
      shared: vi.spyOn(shared, 'dispose'),
      own: vi.spyOn(own, 'dispose'),
      steel: vi.spyOn(steel, 'dispose'),
      basic: vi.spyOn(basic, 'dispose'),
      textured: vi.spyOn(textured, 'dispose'),
      texture: vi.spyOn(texture, 'dispose'),
      instanced: vi.spyOn(instanced, 'dispose'),
    };

    disposeObject(root);

    for (const [name, spy] of Object.entries(spies)) {
      expect(spy, name).toHaveBeenCalledTimes(1);
    }
  });

  it('is a no-op for objects without resources', () => {
    expect(() => {
      disposeObject(new THREE.Group());
    }).not.toThrow();
  });
});
