/**
 * @file environment.ts
 * @brief Ground plane, sky dome and lights: everything scenic, in one named group so a later
 *        scenery pass can replace it wholesale (spec 6.4 scenery hook).
 */
import * as THREE from 'three';
import { toThree } from './coords';
import { PALETTE } from './palette';

/** Sim height of the ground plane (m). */
export const GROUND_Z = -0.3;

/** Half-extent of the square ground plane (m); far beyond the track and the camera far plane. */
const GROUND_HALF_SIZE = 6000;
/** Radius of the sky dome (m); must stay inside the camera far plane. */
const SKY_RADIUS = 4000;
const SKY_WIDTH_SEGMENTS = 32;
const SKY_HEIGHT_SEGMENTS = 16;

/**
 * Light intensities. Three.js uses physical light units, so a diffuse surface returns
 * `albedo * intensity * cos / pi`: an up-facing surface gets about
 * `(0.7 * hemisphere + 0.74 * sun) / pi` of its albedo, which these values keep near 1.2, so dark
 * colours such as the maroon lift track stay readable without clipping the ground.
 */
const HEMISPHERE_INTENSITY = 2.4;
const SUN_INTENSITY = 3;

/** The ground: a flat plane at sim z = -0.3. */
function buildGround(): THREE.Mesh {
  const geometry = new THREE.PlaneGeometry(2 * GROUND_HALF_SIZE, 2 * GROUND_HALF_SIZE);
  geometry.rotateX(-Math.PI / 2); // lie flat, facing up
  const mesh = new THREE.Mesh(
    geometry,
    new THREE.MeshLambertMaterial({ color: new THREE.Color().setHex(PALETTE.ground) }),
  );
  mesh.position.copy(toThree(0, 0, GROUND_Z));
  mesh.name = 'ground';
  return mesh;
}

/** The sky: an inside-out sphere whose vertex colours blend horizon -> zenith by height. */
function buildSky(): THREE.Mesh {
  const geometry = new THREE.SphereGeometry(SKY_RADIUS, SKY_WIDTH_SEGMENTS, SKY_HEIGHT_SEGMENTS);
  const horizon = new THREE.Color().setHex(PALETTE.skyHorizon);
  const zenith = new THREE.Color().setHex(PALETTE.skyTop);
  const position = geometry.getAttribute('position');
  const colours = new Float32Array(3 * position.count);
  const blended = new THREE.Color();
  for (let i = 0; i < position.count; i++) {
    // Below the horizon keeps the horizon colour; the ground plane hides most of it anyway.
    const height = Math.max(position.getY(i), 0) / SKY_RADIUS;
    blended.copy(horizon).lerp(zenith, Math.sqrt(height));
    blended.toArray(colours, 3 * i);
  }
  geometry.setAttribute('color', new THREE.BufferAttribute(colours, 3));
  const mesh = new THREE.Mesh(
    geometry,
    new THREE.MeshBasicMaterial({
      vertexColors: true,
      side: THREE.BackSide,
      depthWrite: false,
      fog: false,
    }),
  );
  mesh.name = 'sky';
  mesh.renderOrder = -1;
  return mesh;
}

/** Soft sky/ground fill light plus a low sun. */
function buildLights(): THREE.Group {
  const lights = new THREE.Group();
  lights.name = 'lights';
  lights.add(
    new THREE.HemisphereLight(
      new THREE.Color().setHex(PALETTE.skyTop),
      new THREE.Color().setHex(PALETTE.ground),
      HEMISPHERE_INTENSITY,
    ),
  );
  const sun = new THREE.DirectionalLight(0xfff4e0, SUN_INTENSITY);
  sun.position.set(300, 400, -200);
  lights.add(sun);
  return lights;
}

/** The whole environment, named `environment`. */
export function buildEnvironment(): THREE.Group {
  const group = new THREE.Group();
  group.name = 'environment';
  group.add(buildGround(), buildSky(), buildLights());
  return group;
}
