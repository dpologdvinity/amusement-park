/**
 * @file supports.test.ts
 * @brief Support planning: spacing, lattice/pier classification, and Review Focus 5 (columns
 *        must not pass through lower track at a helix crossing).
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { buildSupportGroup, planSupports } from '../src/scene/supports';
import type { TrackSamples, ZoneRange } from '../src/sim/api';
import type { TrackStyleRange } from '../src/scene/trackMesh';
import { helixTrack, lineTrack, type SyntheticTrack } from './helpers/syntheticTrack';

const HEARTLINE = 1.1;
const GROUND = -0.3;
/** Rail plane to spine bottom: 0.85 m to the spine centre plus its 0.20 m radius. */
const SPINE_DROP = 1.05;
/** Rail plane to tie level, where a column under ladder-style track ends (no spine there). */
const TIE_DROP = 0.15;
/** Binding clearance ruling T5-clear: base at least this far above a lower heartline. */
const LOWER_CLEARANCE = 1.2;

/** Plan supports for a synthetic track; all `main` style unless `styles` says otherwise. */
function plan(track: SyntheticTrack, styles?: TrackStyleRange[]): ReturnType<typeof planSupports> {
  return planSupports(
    track.samples,
    HEARTLINE,
    GROUND,
    track.trackLength,
    styles ?? [{ sBegin: 0, sEnd: track.trackLength, style: 'main' }],
  );
}

describe('planSupports', () => {
  it('puts lattice columns every 10 m under a straight track at 30 m', () => {
    const specs = plan(lineTrack(200, 30, 0.25));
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
    expect(plan(lineTrack(100, 1.2, 0.25))).toEqual([]);
  });

  it('ends columns under ladder-style track at tie level, with no spine to hang from', () => {
    const track = lineTrack(200, 30, 0.25);
    const specs = plan(track, [{ sBegin: 0, sEnd: track.trackLength, style: 'ladder' }]);
    expect(specs.length).toBeGreaterThanOrEqual(20);
    for (const spec of specs) {
      expect(spec.top[2]).toBeCloseTo(30 - HEARTLINE - TIE_DROP, 9);
    }
  });

  it('mixes spine-bottom and tie-level tops by the style at each support', () => {
    const track = lineTrack(200, 30, 0.25);
    const specs = plan(track, [
      { sBegin: 0, sEnd: 100, style: 'main' },
      { sBegin: 100, sEnd: track.trackLength, style: 'ladder' },
    ]);
    const spineTops = specs.filter((spec) => spec.top[0] < 100);
    const tieTops = specs.filter((spec) => spec.top[0] >= 100);
    expect(spineTops.length).toBeGreaterThan(5);
    expect(tieTops.length).toBeGreaterThan(5);
    expect(
      spineTops.every((spec) => Math.abs(spec.top[2] - (30 - HEARTLINE - SPINE_DROP)) < 1e-9),
    ).toBe(true);
    expect(
      tieTops.every((spec) => Math.abs(spec.top[2] - (30 - HEARTLINE - TIE_DROP)) < 1e-9),
    ).toBe(true);
  });

  it('uses plain columns between 8 and 25 m and piers below 8 m', () => {
    const mid = plan(lineTrack(100, 15, 0.25));
    expect(mid.length).toBeGreaterThan(0);
    expect(mid.every((spec) => spec.kind === 'column' && !spec.pier)).toBe(true);
    const low = plan(lineTrack(100, 6, 0.25));
    expect(low.length).toBeGreaterThan(0);
    expect(low.every((spec) => spec.pier)).toBe(true);
  });

  it('stops columns above the lower turn of a helix (Review Focus 5)', () => {
    // Two turns, 10 m apart vertically, crossing over each other in plan view.
    const track = helixTrack(20, 2, 10, 20, 0.25);
    const { samples, trackLength } = track;
    const specs = plan(track);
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
        // T5-clear: clear the lower train's envelope, not just its rail.
        expect(spec.base[2]).toBeGreaterThanOrEqual(z + LOWER_CLEARANCE);
        constrained++;
      }
    }
    expect(constrained).toBeGreaterThan(0);
    // Upper-turn columns end on the lower turn, not on the ground.
    expect(specs.some((spec) => spec.base[2] > GROUND + 5)).toBe(true);
  });
});

/**
 * Two straight tracks along x packed into one sample set: a lower one at y = 0, z = 10 (s in
 * [0, 200)) and an upper one at y = `offset`, z = 40 (s in [200, 400)) running over it.
 */
function crossingLines(offset: number): SyntheticTrack {
  const lower = lineTrack(200, 10, 0.25).samples;
  const upper = lineTrack(200, 40, 0.25).samples;
  const n = lower.s.length;
  const samples: TrackSamples = {
    s: new Float64Array(2 * n),
    pos: new Float64Array(6 * n),
    tangent: new Float64Array(6 * n),
    up: new Float64Array(6 * n),
  };
  samples.s.set(lower.s);
  samples.pos.set(lower.pos);
  samples.tangent.set(lower.tangent);
  samples.up.set(lower.up);
  for (let i = 0; i < n; i++) {
    samples.s[n + i] = 200 + (upper.s[i] ?? 0);
    samples.pos.set([upper.pos[3 * i] ?? 0, offset, 40], 3 * (n + i));
    samples.tangent.set(upper.tangent.subarray(3 * i, 3 * i + 3), 3 * (n + i));
    samples.up.set(upper.up.subarray(3 * i, 3 * i + 3), 3 * (n + i));
  }
  return { samples, trackLength: 400 };
}

/** Plan supports for `crossingLines`, with the lower track optionally a Chain zone (catwalk). */
function planCrossing(
  offset: number,
  lowerIsChain: boolean,
  chain: ZoneRange = { kind: 'Chain', sBegin: 0, sEnd: 200 },
): ReturnType<typeof planSupports> {
  const track = crossingLines(offset);
  const zones: ZoneRange[] = lowerIsChain ? [chain] : [];
  return planSupports(
    track.samples,
    HEARTLINE,
    GROUND,
    track.trackLength,
    [{ sBegin: 0, sEnd: 400, style: 'main' }],
    zones,
  );
}

/** Upper-track supports (their tops are at the upper rail plane, over x in [30, 170]). */
function upperLattices(specs: ReturnType<typeof planSupports>): ReturnType<typeof planSupports> {
  return specs.filter((spec) => spec.top[2] > 30 && spec.top[0] > 30 && spec.top[0] < 170);
}

describe('support footprint clearance', () => {
  // Lower envelope half-width 0.8 m + lattice leg reach about 1.09 m + 0.3 m margin = 2.19 m.
  it('shortens a lattice tower 2.0 m off the axis of lower track (footprint overlaps the train)', () => {
    const towers = upperLattices(planCrossing(2.0, false));
    expect(towers.length).toBeGreaterThan(10);
    for (const tower of towers) {
      expect(tower.base[2]).toBeGreaterThanOrEqual(10 + LOWER_CLEARANCE);
    }
  });

  it('shortens a lattice tower 2.2 m off the axis of a lower Chain zone (catwalk reaches 1.95 m)', () => {
    const towers = upperLattices(planCrossing(2.2, true));
    expect(towers.length).toBeGreaterThan(10);
    for (const tower of towers) {
      expect(tower.base[2]).toBeGreaterThanOrEqual(10 + LOWER_CLEARANCE);
    }
  });

  it('leaves a tower alone when its whole footprint clears the lower train', () => {
    const towers = upperLattices(planCrossing(2.5, false));
    expect(towers.length).toBeGreaterThan(10);
    expect(towers.every((tower) => tower.base[2] === GROUND)).toBe(true);
  });

  it('still clears a lower Chain zone out to the catwalk, footprint and margin (about 3.3 m)', () => {
    expect(upperLattices(planCrossing(3.2, true)).every((t) => t.base[2] > GROUND)).toBe(true);
    expect(upperLattices(planCrossing(3.5, true)).every((t) => t.base[2] === GROUND)).toBe(true);
  });
});

describe('support footprint clearance under a Chain zone that wraps the seam', () => {
  // Chain [150, 50) on the 400 m lap covers the lower track over x in [150, 200) and [0, 50).
  // A tower 2.2 m off the axis clears the plain 0.8 m train envelope but not the 1.95 m catwalk.
  const wrapping: ZoneRange = { kind: 'Chain', sBegin: 150, sEnd: 50 };
  const towers = (xMin: number, xMax: number): ReturnType<typeof planSupports> =>
    upperLattices(planCrossing(2.2, true, wrapping)).filter(
      (tower) => tower.top[0] > xMin && tower.top[0] < xMax,
    );

  it('shortens towers over the part of the zone after the seam (s in [0, 50))', () => {
    const near = towers(30, 45);
    expect(near.length).toBeGreaterThan(0);
    for (const tower of near) expect(tower.base[2]).toBeGreaterThanOrEqual(10 + LOWER_CLEARANCE);
  });

  it('shortens towers over the part of the zone before the seam (s in [150, 200))', () => {
    const near = towers(155, 170);
    expect(near.length).toBeGreaterThan(0);
    for (const tower of near) expect(tower.base[2]).toBeGreaterThanOrEqual(10 + LOWER_CLEARANCE);
  });

  it('leaves towers over the lower track outside the zone alone', () => {
    const clear = towers(60, 140);
    expect(clear.length).toBeGreaterThan(0);
    expect(clear.every((tower) => tower.base[2] === GROUND)).toBe(true);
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
    const group = buildSupportGroup(plan(lineTrack(200, 30, 0.25)));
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
