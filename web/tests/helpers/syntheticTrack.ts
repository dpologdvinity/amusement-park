/**
 * @file syntheticTrack.ts
 * @brief Small analytic tracks (circle, straight line, helix) packed as `TrackSamples`, for tests
 *        that must not depend on the WASM module. Sim coordinates: x east, y north, z up.
 */
import type { TrackSamples } from '../../src/sim/api';

/** Samples plus the closed-loop length they imply. */
export interface SyntheticTrack {
  samples: TrackSamples;
  trackLength: number;
}

/** Allocate empty sample arrays for `n` samples. */
function allocate(n: number): TrackSamples {
  return {
    s: new Float64Array(n),
    pos: new Float64Array(3 * n),
    tangent: new Float64Array(3 * n),
    up: new Float64Array(3 * n),
  };
}

/** Write sample `i` (up is world +z for every synthetic track). */
function put(
  out: TrackSamples,
  i: number,
  s: number,
  pos: readonly [number, number, number],
  tangent: readonly [number, number, number],
): void {
  out.s[i] = s;
  out.pos.set(pos, 3 * i);
  out.tangent.set(tangent, 3 * i);
  out.up.set([0, 0, 1], 3 * i);
}

/** A flat counter-clockwise circle at height `z`; sample 0 is at (radius, 0), no duplicate end. */
export function circleTrack(radius: number, n: number, z: number): SyntheticTrack {
  const samples = allocate(n);
  const trackLength = 2 * Math.PI * radius;
  for (let i = 0; i < n; i++) {
    const theta = (2 * Math.PI * i) / n;
    put(
      samples,
      i,
      (trackLength * i) / n,
      [radius * Math.cos(theta), radius * Math.sin(theta), z],
      [-Math.sin(theta), Math.cos(theta), 0],
    );
  }
  return { samples, trackLength };
}

/** A level straight line along +x at height `z`, one sample per `spacing` metres. */
export function lineTrack(length: number, z: number, spacing: number): SyntheticTrack {
  const n = Math.floor(length / spacing);
  const samples = allocate(n);
  for (let i = 0; i < n; i++) {
    put(samples, i, i * spacing, [i * spacing, 0, z], [1, 0, 0]);
  }
  return { samples, trackLength: n * spacing };
}

/**
 * A helix of `turns` turns climbing `pitch` metres per turn from height `z0`, so consecutive
 * turns cross over each other in plan view with `pitch` metres between them.
 */
export function helixTrack(
  radius: number,
  turns: number,
  pitch: number,
  z0: number,
  spacing: number,
): SyntheticTrack {
  const run = Math.hypot(2 * Math.PI * radius, pitch); // arc length of one turn
  const n = Math.floor((turns * run) / spacing);
  const samples = allocate(n);
  for (let i = 0; i < n; i++) {
    const theta = (2 * Math.PI * i * spacing) / run;
    const z = z0 + (pitch * theta) / (2 * Math.PI);
    const slope = pitch / (2 * Math.PI * radius);
    const norm = Math.hypot(1, slope);
    put(
      samples,
      i,
      i * spacing,
      [radius * Math.cos(theta), radius * Math.sin(theta), z],
      [-Math.sin(theta) / norm, Math.cos(theta) / norm, slope / norm],
    );
  }
  return { samples, trackLength: n * spacing };
}
