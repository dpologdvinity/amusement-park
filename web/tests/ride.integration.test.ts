/**
 * @file ride.integration.test.ts
 * @brief Full ride through the real WebAssembly module and the real baked `.trk`, in Node.
 *        Needs `npm run build:wasm` and `npm run build:track` first (they write the gitignored
 *        `src/wasm/generated/*` and `public/ride-of-steel.{trk,expect.json}`).
 *
 * The top speed is compared with the native `calibrate` run (the `.expect.json` fixture), which
 * simulates the same physics core: a mismatch means the WASM build or the wrapper diverges.
 */
import { readFileSync } from 'node:fs';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { CoasterSim, fetchTrack } from '../src/sim/api';

const MPH = 0.44704; // m/s per mph
const PUBLIC = new URL('../public/', import.meta.url);
const WASM = new URL('../src/wasm/generated/coaster.wasm', import.meta.url);

/** Read a build output, with a pointer to the npm script that creates it if it is missing. */
function readBuilt(url: URL, script: string): Buffer {
  try {
    return readFileSync(url);
  } catch {
    throw new Error(`${url.pathname} is missing: run \`npm run ${script}\` first`);
  }
}

function wasmBinary(): Uint8Array {
  return new Uint8Array(readBuilt(WASM, 'build:wasm'));
}

function trackBytes(): ArrayBuffer {
  const bytes = readBuilt(new URL('ride-of-steel.trk', PUBLIC), 'build:track');
  return new Uint8Array(bytes).buffer;
}

afterEach(() => {
  vi.unstubAllGlobals();
});

describe('full ride through WASM', () => {
  it('completes a lap and matches the native top speed', async () => {
    const expected = JSON.parse(
      readBuilt(new URL('ride-of-steel.expect.json', PUBLIC), 'build:track').toString('utf8'),
    ) as { maxSpeedMps: number };
    const sim = await CoasterSim.load(trackBytes(), { wasmBinary: wasmBinary() });

    expect(sim.trackLength).toBeGreaterThan(1000);
    expect(sim.heartlineHeight).toBeGreaterThan(0);
    expect(sim.trackSamples.s.length).toBeGreaterThan(100);
    expect(sim.trackSamples.pos.length).toBe(3 * sim.trackSamples.s.length);
    expect(sim.zones.map((zone) => zone.kind)).toEqual(
      expect.arrayContaining(['Station', 'Chain', 'Brake']),
    );

    sim.reset();
    expect(sim.snapshot().atRestInStation).toBe(true);
    expect(sim.dispatch()).toBe(true);
    expect(sim.dispatch()).toBe(false); // already dispatched

    // Sample every 10 steps (10 ms): near the maximum dv/dt is ~0, so this loses almost nothing.
    const maxSteps = 600_000; // 600 s
    let maxSpeed = 0;
    let steps = 0;
    let snap = sim.snapshot();
    while (!snap.rideComplete && steps < maxSteps) {
      sim.step(10);
      steps += 10;
      snap = sim.snapshot();
      maxSpeed = Math.max(maxSpeed, snap.v);
    }

    expect(snap.rideComplete).toBe(true);
    expect(snap.lap).toBeGreaterThanOrEqual(1);
    expect(snap.t).toBeLessThan(600);
    expect(Math.abs(maxSpeed - expected.maxSpeedMps)).toBeLessThan(0.1 * MPH);
  });

  it('rejects garbage track bytes with the ABI error message', async () => {
    const garbage = new Uint8Array(16).fill(7).buffer;
    await expect(CoasterSim.load(garbage, { wasmBinary: wasmBinary() })).rejects.toThrow(/magic/);
  });
});

describe('fetchTrack', () => {
  it('rejects a 404 with the URL and status', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn(() => Promise.resolve(new Response('nope', { status: 404 }))),
    );
    await expect(fetchTrack('ride-of-steel.trk')).rejects.toThrow('ride-of-steel.trk: HTTP 404');
  });

  it('returns the body of a successful response', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn(() => Promise.resolve(new Response(new Uint8Array([1, 2, 3])))),
    );
    expect(new Uint8Array(await fetchTrack('x.trk'))).toEqual(new Uint8Array([1, 2, 3]));
  });
});
