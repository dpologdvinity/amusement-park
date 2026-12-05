/**
 * @file snapshot.test.ts
 * @brief Unit tests for decoding the ABI snapshot buffer and interpolating between two snapshots.
 */
import { describe, expect, it } from 'vitest';
import { decodeSnapshot, interpolateSnapshots, type SimSnapshot } from '../src/sim/snapshot';

const HEADER = 13;
const STRIDE = 9;
const TRACK_LENGTH = 1000;

/** A synthetic buffer in the ABI layout (wasm/coaster_api.h) with `cars` cars. */
function buffer(cars: number): Float64Array {
  const buf = new Float64Array(HEADER + STRIDE * cars);
  buf.set([12.5, 100, 20, 1.5, 0, 1.1, 0.2, -0.3, 5, 1, 1, cars, 0]);
  for (let i = 0; i < cars; i++) {
    const base = HEADER + STRIDE * i;
    buf.set([i, 2 * i, 3 * i, 1, 0, 0, 0, 0, 1], base);
  }
  return buf;
}

function snapshot(overrides: Partial<SimSnapshot>): SimSnapshot {
  return {
    t: 0,
    s: 0,
    v: 0,
    a: 0,
    lap: 0,
    g: { vertical: 1, lateral: 0, longitudinal: 0 },
    activeZoneMask: 0,
    atRestInStation: false,
    dispatched: true,
    rideComplete: false,
    cars: [{ pos: [0, 0, 0], tangent: [1, 0, 0], up: [0, 0, 1] }],
    ...overrides,
  };
}

describe('decodeSnapshot', () => {
  it('decodes a synthetic buffer with 8 cars (length 85)', () => {
    const buf = buffer(8);
    expect(buf.length).toBe(85);
    const snap = decodeSnapshot(buf);
    expect(snap).toMatchObject({
      t: 12.5,
      s: 100,
      v: 20,
      a: 1.5,
      lap: 0,
      g: { vertical: 1.1, lateral: 0.2, longitudinal: -0.3 },
      activeZoneMask: 5,
      atRestInStation: true,
      dispatched: true,
      rideComplete: false,
    });
    expect(snap.cars).toHaveLength(8);
    expect(snap.cars[3]).toEqual({ pos: [3, 6, 9], tangent: [1, 0, 0], up: [0, 0, 1] });
  });

  it('reads the ride-complete flag from index 12', () => {
    const buf = buffer(1);
    buf[12] = 1;
    buf[9] = 0;
    expect(decodeSnapshot(buf)).toMatchObject({ rideComplete: true, atRestInStation: false });
  });

  it('throws on a length that does not match the car count', () => {
    expect(() => decodeSnapshot(buffer(8).subarray(0, 84))).toThrow(/length/);
    expect(() => decodeSnapshot(new Float64Array(3))).toThrow(/length/);
  });
});

describe('interpolateSnapshots', () => {
  const a = snapshot({ t: 1, s: 10, v: 10, lap: 2, dispatched: false });
  const b = snapshot({
    t: 1.001,
    s: 20,
    v: 20,
    lap: 2,
    atRestInStation: true,
    activeZoneMask: 4,
    cars: [{ pos: [10, 0, 0], tangent: [0, 1, 0], up: [0, 0, 1] }],
  });

  it('returns a at alpha 0 and b at alpha 1', () => {
    expect(interpolateSnapshots(a, b, 0, TRACK_LENGTH)).toMatchObject({
      t: 1,
      s: 10,
      v: 10,
      cars: [{ pos: [0, 0, 0] }],
    });
    const end = interpolateSnapshots(a, b, 1, TRACK_LENGTH);
    expect(end.s).toBeCloseTo(20);
    expect(end.cars[0]?.pos).toEqual([10, 0, 0]);
    expect(end.cars[0]?.tangent[1]).toBeCloseTo(1);
  });

  it('takes booleans, lap and mask from b', () => {
    const mid = interpolateSnapshots(a, b, 0.5, TRACK_LENGTH);
    expect(mid).toMatchObject({ atRestInStation: true, dispatched: true, activeZoneMask: 4 });
    expect(mid.s).toBeCloseTo(15);
    expect(mid.cars[0]?.pos[0]).toBeCloseTo(5);
  });

  it('interpolates s across the lap seam', () => {
    const before = snapshot({ s: TRACK_LENGTH - 1, lap: 0 });
    const after = snapshot({ s: 0.5, lap: 1 });
    expect(interpolateSnapshots(before, after, 0.5, TRACK_LENGTH).s).toBeCloseTo(
      TRACK_LENGTH - 0.25,
    );
    expect(interpolateSnapshots(before, after, 1, TRACK_LENGTH).s).toBeCloseTo(0.5);
  });

  it('keeps tangent and up unit length', () => {
    const mid = interpolateSnapshots(a, b, 0.5, TRACK_LENGTH);
    const car = mid.cars[0];
    expect(car).toBeDefined();
    for (const vec of [car?.tangent ?? [0, 0, 0], car?.up ?? [0, 0, 0]]) {
      expect(Math.hypot(vec[0] ?? 0, vec[1] ?? 0, vec[2] ?? 0)).toBeCloseTo(1, 12);
    }
  });

  it('rejects snapshots with different car counts', () => {
    const wide = snapshot({ cars: [...a.cars, ...a.cars] });
    expect(() => interpolateSnapshots(a, wide, 0.5, TRACK_LENGTH)).toThrow(/cars/);
  });
});
