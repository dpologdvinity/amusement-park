/**
 * @file fisheye.test.ts
 * @brief The TypeScript mirror of the fisheye shader's barrel formula (centre fixed, corners map to
 *        corners, distortion circular in pixels) and the pass's `aspect` uniform.
 */
import { describe, expect, it } from 'vitest';
import { barrelSource, createFisheyePass, FISHEYE_K } from '../src/camera/fisheye';

const ASPECTS = [1, 16 / 9, 4 / 3, 0.5];

describe('barrelSource', () => {
  it('leaves the centre fixed at every aspect', () => {
    for (const aspect of ASPECTS) {
      const [x, y] = barrelSource(0, 0, FISHEYE_K, aspect);
      expect(x).toBeCloseTo(0, 12);
      expect(y).toBeCloseTo(0, 12);
    }
  });

  it('maps the four corners to the corners at every aspect', () => {
    for (const aspect of ASPECTS) {
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          const [x, y] = barrelSource(sx, sy, FISHEYE_K, aspect);
          expect(x).toBeCloseTo(sx, 12);
          expect(y).toBeCloseTo(sy, 12);
        }
      }
    }
  });

  it('is the identity at k = 0', () => {
    const [x, y] = barrelSource(0.3, -0.7, 0, 16 / 9);
    expect(x).toBeCloseTo(0.3, 12);
    expect(y).toBeCloseTo(-0.7, 12);
  });

  it('magnifies the middle: an edge midpoint samples inside the edge', () => {
    // At 1:1 the edge midpoint (1, 0) has r2 = 1 of the corner's 2, so it maps to
    // (1 + k) / (1 + 2k) < 1.
    const [x] = barrelSource(1, 0, FISHEYE_K, 1);
    expect(x).toBeCloseTo((1 + FISHEYE_K) / (1 + 2 * FISHEYE_K), 12);
    expect(x).toBeLessThan(1);
  });

  it('is circular in pixels: equal pixel radius gives an equal scale factor', () => {
    const aspect = 16 / 9;
    // Half-height = 1 unit of NDC y = `aspect` units of NDC x in pixels. The point (1/aspect, 0)
    // is the same pixel distance from the centre as (0, 1).
    const [sx] = barrelSource(1 / aspect, 0, FISHEYE_K, aspect);
    const [, sy] = barrelSource(0, 1, FISHEYE_K, aspect);
    expect(sx * aspect).toBeCloseTo(sy, 12);
  });

  it('matches the unscaled formula at aspect 1', () => {
    const d: [number, number] = [0.6, -0.4];
    const r2 = d[0] * d[0] + d[1] * d[1];
    const scale = (1 + FISHEYE_K * r2) / (1 + 2 * FISHEYE_K);
    const [x, y] = barrelSource(d[0], d[1], FISHEYE_K, 1);
    expect(x).toBeCloseTo(d[0] * scale, 12);
    expect(y).toBeCloseTo(d[1] * scale, 12);
  });
});

describe('createFisheyePass aspect', () => {
  it('has an aspect uniform defaulting to 1', () => {
    const pass = createFisheyePass(FISHEYE_K);
    expect(pass.uniforms['aspect']?.value).toBe(1);
    pass.dispose();
  });

  it('accepts an initial aspect and rejects a non-positive one', () => {
    const pass = createFisheyePass(FISHEYE_K, 2);
    expect(pass.uniforms['aspect']?.value).toBe(2);
    pass.dispose();
    expect(() => createFisheyePass(FISHEYE_K, 0)).toThrow(/aspect/);
  });

  it('shader source declares and uses the aspect uniform', () => {
    const pass = createFisheyePass(FISHEYE_K);
    const source = (pass.material as { fragmentShader: string }).fragmentShader;
    expect(source).toContain('uniform float aspect');
    pass.dispose();
  });
});
