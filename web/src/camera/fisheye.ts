/**
 * @file fisheye.ts
 * @brief Optional barrel-distortion post-process (spec 6.4, off by default). Each output pixel at
 *        offset `d` from the centre (in -1..1) samples the scene at `d * (1 + k r2) / (1 + 2k)`:
 *        the centre is magnified, the edges are compressed, and the corners still map to the
 *        corners so no border has to be invented.
 *
 * `r2` is measured in PIXELS, so the distortion is circular rather than elliptical on a wide
 * window: with `p = (d.x * aspect, d.y)`, `r2 = |p|^2 * 2 / (aspect^2 + 1)`. The factor
 * `2 / (aspect^2 + 1)` normalises the corner (`|p|^2 = aspect^2 + 1`) to `r2 = 2`, so the corners
 * map to the corners at every aspect, and at aspect 1 this is the plain `|d|^2`.
 * `barrelSource` mirrors the GLSL below so the formula is testable without a GPU.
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
uniform float aspect;
varying vec2 vUv;
void main() {
  vec2 d = vUv * 2.0 - 1.0;
  vec2 p = vec2(d.x * aspect, d.y);
  float r2 = dot(p, p) * 2.0 / (aspect * aspect + 1.0);
  vec2 source = d * (1.0 + k * r2) / (1.0 + 2.0 * k);
  gl_FragColor = texture2D(tDiffuse, source * 0.5 + 0.5);
}
`;

/** Default barrel strength used by the ride. */
export const FISHEYE_K = 0.12;

/**
 * TypeScript mirror of the fragment shader: the scene position (in -1..1) sampled by the output
 * pixel at offset (`dx`, `dy`), for barrel strength `k` on a window of the given `aspect`.
 */
export function barrelSource(dx: number, dy: number, k: number, aspect: number): [number, number] {
  const px = dx * aspect;
  const r2 = ((px * px + dy * dy) * 2) / (aspect * aspect + 1);
  const scale = (1 + k * r2) / (1 + 2 * k);
  return [dx * scale, dy * scale];
}

/**
 * A full-screen barrel-distortion pass with strength `k` (0 is the identity) for a window of the
 * given `aspect` (width / height); update `uniforms.aspect` when the window is resized.
 * @throws Error if `aspect` is not a positive finite number.
 */
export function createFisheyePass(k: number, aspect = 1): ShaderPass {
  if (!Number.isFinite(aspect) || aspect <= 0) {
    throw new Error(`aspect must be a positive finite number, got ${aspect}`);
  }
  return new ShaderPass({
    name: 'FisheyeShader',
    uniforms: { tDiffuse: { value: null }, k: { value: k }, aspect: { value: aspect } },
    vertexShader: VERTEX_SHADER,
    fragmentShader: FRAGMENT_SHADER,
  });
}
