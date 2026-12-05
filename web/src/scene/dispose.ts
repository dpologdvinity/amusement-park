/**
 * @file dispose.ts
 * @brief Free the GPU resources of a scene subtree. Three.js never releases geometries, materials
 *        or textures on its own, so whoever builds a group (track, supports, train) disposes it.
 */
import * as THREE from 'three';

/** Dispose every texture held by a material property. */
function disposeTextures(material: THREE.Material, seen: Set<unknown>): void {
  for (const value of Object.values(material)) {
    if (value instanceof THREE.Texture && !seen.has(value)) {
      seen.add(value);
      value.dispose();
    }
  }
}

/**
 * Dispose every geometry, material (including material arrays), material texture and instanced
 * mesh reachable from `root`, each exactly once even when meshes share them. The objects stay
 * valid CPU-side; only the GPU copies are released (Three.js re-uploads on the next use).
 */
export function disposeObject(root: THREE.Object3D): void {
  const seen = new Set<unknown>();
  const once = (resource: { dispose(): void }): boolean => {
    if (seen.has(resource)) {
      return false;
    }
    seen.add(resource);
    return true;
  };
  root.traverse((object) => {
    if (object instanceof THREE.InstancedMesh && once(object)) {
      object.dispose(); // frees the instance matrix and colour buffers
    }
    if (
      object instanceof THREE.Mesh ||
      object instanceof THREE.Line ||
      object instanceof THREE.Points
    ) {
      const geometry = object.geometry as THREE.BufferGeometry;
      if (once(geometry)) {
        geometry.dispose();
      }
      const material = object.material as THREE.Material | THREE.Material[];
      for (const entry of Array.isArray(material) ? material : [material]) {
        disposeTextures(entry, seen);
        if (once(entry)) {
          entry.dispose();
        }
      }
    }
  });
}
