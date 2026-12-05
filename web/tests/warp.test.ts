/**
 * @file warp.test.ts
 * @brief `?warp=` parsing and the fast-forward helper: bad input is ignored, and the sim only ever
 *        sees reset, dispatch and whole-millisecond steps that add up to the requested time.
 */
import { describe, expect, it } from 'vitest';
import { MAX_WARP_SECONDS, parseWarp, warpSim } from '../src/warp';

describe('parseWarp', () => {
  it('reads a positive number of seconds', () => {
    expect(parseWarp('?warp=78')).toBe(78);
    expect(parseWarp('?x=1&warp=12.5')).toBe(12.5);
  });

  it.each(['', '?warp=', '?warp=abc', '?warp=0', '?warp=-3', '?warp=NaN', '?warp=Infinity'])(
    'ignores %j',
    (search) => {
      expect(parseWarp(search)).toBeNull();
    },
  );

  it('rejects a warp longer than the cap', () => {
    expect(parseWarp(`?warp=${MAX_WARP_SECONDS}`)).toBe(MAX_WARP_SECONDS);
    expect(parseWarp(`?warp=${MAX_WARP_SECONDS + 1}`)).toBeNull();
  });
});

describe('warpSim', () => {
  it('resets, dispatches, then steps exactly the requested time in small chunks', async () => {
    const calls: string[] = [];
    const chunks: number[] = [];
    await warpSim(
      {
        reset: () => calls.push('reset'),
        dispatch: () => {
          calls.push('dispatch');
          return true;
        },
        step: (n) => chunks.push(n),
      },
      12.5,
    );
    expect(calls).toEqual(['reset', 'dispatch']);
    expect(chunks.reduce((a, b) => a + b, 0)).toBe(12_500);
    expect(Math.max(...chunks)).toBeLessThanOrEqual(5000);
    expect(chunks.length).toBeGreaterThan(1);
  });

  it('yields to the event loop between chunks', async () => {
    let steps = 0;
    let ticks = 0;
    const timer = setInterval(() => {
      ticks += 1;
    }, 0);
    await warpSim({ reset: () => undefined, dispatch: () => true, step: (n) => (steps += n) }, 20);
    clearInterval(timer);
    expect(steps).toBe(20_000);
    expect(ticks).toBeGreaterThan(0);
  });
});
