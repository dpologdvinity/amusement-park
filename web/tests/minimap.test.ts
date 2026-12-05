/**
 * @file minimap.test.ts
 * @brief Plan-view minimap projection: the track fits inside the padded square, north is up and
 *        the aspect ratio is preserved.
 */
import { describe, expect, it } from 'vitest';
import { minimapProjection } from '../src/ui/minimap';
import type { TrackSamples } from '../src/sim/api';

/** Samples along the given (x, y) points; only `pos` matters to the projection. */
function samplesOf(points: [number, number][]): TrackSamples {
  const pos = new Float64Array(points.length * 3);
  points.forEach(([x, y], i) => pos.set([x, y, 5], 3 * i));
  return {
    s: new Float64Array(points.length),
    pos,
    tangent: new Float64Array(points.length * 3),
    up: new Float64Array(points.length * 3),
  };
}

const POINTS: [number, number][] = [
  [-300, -50],
  [500, -50],
  [500, 80],
  [-300, 80],
  [100, 400],
];

describe('minimapProjection', () => {
  it('fits the track inside [padding, size - padding]', () => {
    const size = 200;
    const padding = 10;
    const project = minimapProjection(samplesOf(POINTS), size, padding);
    const px = POINTS.map(([x, y]) => project(x, y));
    const xs = px.map((p) => p[0]);
    const ys = px.map((p) => p[1]);
    expect(Math.min(...xs)).toBeGreaterThanOrEqual(padding - 1e-9);
    expect(Math.max(...xs)).toBeLessThanOrEqual(size - padding + 1e-9);
    expect(Math.min(...ys)).toBeGreaterThanOrEqual(padding - 1e-9);
    expect(Math.max(...ys)).toBeLessThanOrEqual(size - padding + 1e-9);
    // The longer extent (x: 800 m) spans the whole padded width.
    expect(Math.max(...xs) - Math.min(...xs)).toBeCloseTo(size - 2 * padding, 6);
  });

  it('puts north up: a larger y gives a smaller pixel row', () => {
    const project = minimapProjection(samplesOf(POINTS), 200, 10);
    const south = project(0, 0);
    const north = project(0, 100);
    expect(north[1]).toBeLessThan(south[1]);
  });

  it('puts east right: a larger x gives a larger pixel column', () => {
    const project = minimapProjection(samplesOf(POINTS), 200, 10);
    expect(project(100, 0)[0]).toBeGreaterThan(project(0, 0)[0]);
  });

  it('preserves the aspect ratio (equal scale on both axes)', () => {
    const project = minimapProjection(samplesOf(POINTS), 200, 10);
    const a = project(0, 0);
    const b = project(10, 10);
    expect(b[0] - a[0]).toBeCloseTo(a[1] - b[1], 9);
  });

  it('centres the shorter dimension', () => {
    const project = minimapProjection(samplesOf(POINTS), 200, 10);
    const lo = project(0, -50)[1];
    const hi = project(0, 400)[1];
    // 450 m tall of 800 m wide: leftover vertical space is split evenly.
    expect(lo + hi).toBeCloseTo(200, 6);
  });

  it('copes with a degenerate (single-point) track', () => {
    const project = minimapProjection(samplesOf([[3, 4]]), 100, 5);
    const [x, y] = project(3, 4);
    expect(Number.isFinite(x)).toBe(true);
    expect(Number.isFinite(y)).toBe(true);
  });
});
