/**
 * @file loop.test.ts
 * @brief Tests for the fixed-step loop, driven by a fake Steppable that counts steps and reports
 *        `t = steps * dt` so step counts and interpolation are directly observable.
 */
import { describe, expect, it } from 'vitest';
import { FixedStepLoop, type Steppable } from '../src/sim/loop';
import type { SimSnapshot } from '../src/sim/snapshot';

const TRACK_LENGTH = 1000;

/** Fake simulator: counts steps; `t` is the step count times the fixed step. */
class FakeSim implements Steppable {
  steps = 0;
  step(n: number): void {
    this.steps += n;
  }
  snapshot(): SimSnapshot {
    const t = this.steps * FixedStepLoop.dt;
    return {
      t,
      s: t,
      v: 1,
      a: 0,
      lap: 0,
      g: { vertical: 1, lateral: 0, longitudinal: 0 },
      activeZoneMask: 0,
      atRestInStation: false,
      dispatched: true,
      rideComplete: false,
      cars: [{ pos: [t, 0, 0], tangent: [1, 0, 0], up: [0, 0, 1] }],
    };
  }
}

function make(): { sim: FakeSim; loop: FixedStepLoop } {
  const sim = new FakeSim();
  return { sim, loop: new FixedStepLoop(sim, TRACK_LENGTH) };
}

describe('FixedStepLoop', () => {
  it('takes whole steps and interpolates between the last two snapshots', () => {
    const { sim, loop } = make();
    loop.advance(0.0105);
    expect(sim.steps).toBe(10);
    // prev = step 9 (t = 0.009), curr = step 10 (t = 0.010), alpha = 0.5.
    expect(loop.view().t).toBeCloseTo(0.0095, 9);
  });

  it('caps a huge frame at 250 steps and drops the remaining time', () => {
    const { sim, loop } = make();
    loop.advance(5.0);
    expect(sim.steps).toBe(250);
    expect(Number.isFinite(loop.view().t)).toBe(true);
    expect(loop.view().t).toBeLessThanOrEqual(sim.snapshot().t);
    loop.advance(0.001);
    expect(sim.steps).toBe(251);
  });

  it('takes no steps while paused', () => {
    const { sim, loop } = make();
    loop.paused = true;
    loop.advance(1);
    expect(sim.steps).toBe(0);
    loop.paused = false;
    loop.advance(0.001);
    expect(sim.steps).toBe(1);
  });

  it('resync makes the view equal the current snapshot', () => {
    const { sim, loop } = make();
    loop.advance(0.0105);
    sim.steps = 0;
    loop.resync();
    expect(loop.view()).toEqual(sim.snapshot());
    loop.advance(0.0004);
    expect(sim.steps).toBe(0);
  });

  it('treats negative and NaN frame times as zero', () => {
    const { sim, loop } = make();
    loop.advance(-1);
    loop.advance(Number.NaN);
    expect(sim.steps).toBe(0);
    loop.advance(0.001);
    expect(sim.steps).toBe(1);
  });

  it('does not lose steps to float accumulation over many 1 ms frames', () => {
    const { sim, loop } = make();
    for (let i = 0; i < 1000; i++) loop.advance(0.001);
    expect(sim.steps).toBe(1000);
  });
});
