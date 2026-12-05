/**
 * @file fisheye.ts
 * @brief Optional barrel-distortion post-process (spec 6.4, off by default). Each output pixel at
 *        offset `d` from the centre (in -1..1, corners at radius sqrt 2) samples the scene at
 *        `d * (1 + k r^2) / (1 + 2k)`: the centre is magnified, the edges are compressed, and the
 *        corners still map to the corners so no border has to be invented.
 */
import { ShaderPass } from 'three/examples/jsm/postprocessing/ShaderPass.js';

const VERTEX_SHADER = /* glsl */ `
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}
`;

const FRAGMENT_SHADER = /* glsl */ `
uniform sampler2D tDiffuse;
uniform float k;
varying vec2 vUv;
void main() {
  vec2 d = vUv * 2.0 - 1.0;
  float r2 = dot(d, d);
  vec2 source = d * (1.0 + k * r2) / (1.0 + 2.0 * k);
  gl_FragColor = texture2D(tDiffuse, source * 0.5 + 0.5);
}
`;

/** Default barrel strength used by the ride. */
export const FISHEYE_K = 0.12;

/** A full-screen barrel-distortion pass with strength `k` (0 is the identity). */
export function createFisheyePass(k: number): ShaderPass {
  return new ShaderPass({
    name: 'FisheyeShader',
    uniforms: { tDiffuse: { value: null }, k: { value: k } },
    vertexShader: VERTEX_SHADER,
    fragmentShader: FRAGMENT_SHADER,
  });
}
