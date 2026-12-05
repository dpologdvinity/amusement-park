/**
 * @file simStep.test.ts
 * @brief `CoasterSim.step` turns a failed physics step (nonzero ABI status) into an exception
 *        carrying the core's message, so the frame loop shows the error screen instead of the ride
 *        freezing silently. Uses a fake WASM module; the real module is covered by
 *        ride.integration.test.ts.
 */
import { describe, expect, it, vi } from 'vitest';
import type { CoasterModule } from '../src/wasm/generated/coaster.mjs';

/** What the fake module's `_coaster_step` returns; tests change it. */
const stepStatus = vi.hoisted(() => ({ value: 0, calls: [] as number[] }));

vi.mock('../src/wasm/generated/coaster.mjs', () => {
  const encoder = new TextEncoder();
  const heap = new Uint8Array(1024);
  heap.set(encoder.encode('friction solve diverged'), 512);
  const fake = {
    HEAPU8: heap,
    HEAPF64: new Float64Array(heap.buffer),
    UTF8ToString: (ptr: number): string => (ptr === 512 ? 'friction solve diverged' : ''),
    _malloc: () => 8,
    _free: () => undefined,
    _coaster_load: () => 0,
    _coaster_last_error: () => 512,
    _coaster_reset: () => undefined,
    _coaster_dispatch: () => 0,
    _coaster_step: (n: number) => {
      stepStatus.calls.push(n);
      return stepStatus.value;
    },
    _coaster_snapshot: () => 0,
    _coaster_snapshot_len: () => 0,
    _coaster_track_sample_count: () => 0,
    _coaster_track_samples: () => 0,
    _coaster_zone_count: () => 0,
    _coaster_zones: () => 0,
    _coaster_track_length: () => 100,
    _coaster_heartline_height: () => 1.1,
  } satisfies CoasterModule;
  return { default: () => Promise.resolve(fake) };
});

const { CoasterSim } = await import('../src/sim/api');

describe('CoasterSim.step', () => {
  it('returns normally when the core reports success', async () => {
    stepStatus.value = 0;
    const sim = await CoasterSim.load(new ArrayBuffer(4));
    expect(() => sim.step(5)).not.toThrow();
    expect(stepStatus.calls).toContain(5);
  });

  it('throws the core error message when a step fails', async () => {
    stepStatus.value = 1;
    const sim = await CoasterSim.load(new ArrayBuffer(4));
    expect(() => sim.step(5)).toThrow('friction solve diverged');
  });
});
