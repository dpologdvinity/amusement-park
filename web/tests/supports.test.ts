/**
 * @file supports.test.ts
 * @brief Support planning: spacing, lattice/pier classification, and Review Focus 5 (columns
 *        must not pass through lower track at a helix crossing).
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { buildSupportGroup, planSupports } from '../src/scene/supports';
import { helixTrack, lineTrack } from './helpers/syntheticTrack';

const HEARTLINE = 1.1;
const GROUND = -0.3;
/** Rail plane to spine bottom: 0.85 m to the spine centre plus its 0.20 m radius. */
const SPINE_DROP = 1.05;

describe('planSupports', () => {
  it('puts lattice columns every 10 m under a straight track at 30 m', () => {
    const { samples } = lineTrack(200, 30, 0.25);
    const specs = planSupports(samples, HEARTLINE, GROUND);
    expect(specs.length).toBeGreaterThanOrEqual(20);
    expect(specs.every((spec) => spec.kind === 'lattice')).toBe(true);
    expect(specs.every((spec) => !spec.pier)).toBe(true);
    const xs = specs.map((spec) => spec.top[0]).sort((a, b) => a - b);
    for (let i = 1; i < xs.length; i++) {
      expect((xs[i] ?? 0) - (xs[i - 1] ?? 0)).toBeCloseTo(10, 6);
    }
    for (const spec of specs) {
      expect(spec.base[2]).toBe(GROUND);
      expect(spec.base[0]).toBe(spec.top[0]);
      expect(spec.top[2]).toBeCloseTo(30 - HEARTLINE - SPINE_DROP, 9); // spine bottom
    }
  });

  it('gives no columns for a track at 1.2 m', () => {
    const { samples } = lineTrack(100, 1.2, 0.25);
    expect(planSupports(samples, HEARTLINE, GROUND)).toEqual([]);
  });

  it('uses plain columns between 8 and 25 m and piers below 8 m', () => {
    const mid = planSupports(lineTrack(100, 15, 0.25).samples, HEARTLINE, GROUND);
    expect(mid.length).toBeGreaterThan(0);
    expect(mid.every((spec) => spec.kind === 'column' && !spec.pier)).toBe(true);
    const low = planSupports(lineTrack(100, 6, 0.25).samples, HEARTLINE, GROUND);
    expect(low.length).toBeGreaterThan(0);
    expect(low.every((spec) => spec.pier)).toBe(true);
  });

  it('stops columns above the lower turn of a helix (Review Focus 5)', () => {
    // Two turns, 10 m apart vertically, crossing over each other in plan view.
    const { samples, trackLength } = helixTrack(20, 2, 10, 20, 0.25);
    const specs = planSupports(samples, HEARTLINE, GROUND);
    expect(specs.length).toBeGreaterThan(10);

    const n = samples.s.length;
    let constrained = 0;
    for (const spec of specs) {
      expect(spec.top[2] - spec.base[2]).toBeGreaterThanOrEqual(1); // short stubs are dropped
      const ownS = supportedS(samples, spec.top);
      for (let j = 0; j < n; j++) {
        const dx = (samples.pos[3 * j] ?? 0) - spec.top[0];
        const dy = (samples.pos[3 * j + 1] ?? 0) - spec.top[1];
        const z = samples.pos[3 * j + 2] ?? 0;
        if (Math.hypot(dx, dy) >= 1.5 || z >= spec.top[2]) continue;
        const ds = Math.abs((samples.s[j] ?? 0) - ownS);
        if (Math.min(ds, trackLength - ds) <= 8) continue; // the column's own track
        const railZ = z - HEARTLINE;
        expect(spec.base[2]).toBeGreaterThanOrEqual(railZ + 0.5);
        constrained++;
      }
    }
    expect(constrained).toBeGreaterThan(0);
    // Upper-turn columns end on the lower turn, not on the ground.
    expect(specs.some((spec) => spec.base[2] > GROUND + 5)).toBe(true);
  });
});

/** The s of the sample a column top hangs from: same plan position, rail plane + spine below. */
function supportedS(
  samples: { s: Float64Array; pos: Float64Array },
  top: readonly [number, number, number],
): number {
  let best = 0;
  let bestDistance = Infinity;
  for (let i = 0; i < samples.s.length; i++) {
    const d = Math.hypot(
      (samples.pos[3 * i] ?? 0) - top[0],
      (samples.pos[3 * i + 1] ?? 0) - top[1],
      (samples.pos[3 * i + 2] ?? 0) - HEARTLINE - SPINE_DROP - top[2],
    );
    if (d < bestDistance) {
      bestDistance = d;
      best = i;
    }
  }
  return samples.s[best] ?? 0;
}

describe('buildSupportGroup', () => {
  it('builds instanced meshes with finite geometry', () => {
    const { samples } = lineTrack(200, 30, 0.25);
    const group = buildSupportGroup(planSupports(samples, HEARTLINE, GROUND));
    let instances = 0;
    group.traverse((object) => {
      if (object instanceof THREE.InstancedMesh) {
        instances += object.count;
      }
    });
    expect(instances).toBeGreaterThan(20);
  });

  it('is empty for no specs', () => {
    expect(buildSupportGroup([]).children.length).toBe(0);
  });
});
