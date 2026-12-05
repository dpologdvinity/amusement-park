/**
 * @file teardown.test.ts
 * @brief Teardown runs every cleanup newest first even when some throw, reports the failures
 *        without throwing, and does nothing on a second run.
 */
import { describe, expect, it, vi } from 'vitest';
import { Teardown } from '../src/teardown';

describe('Teardown', () => {
  it('runs cleanups newest first', () => {
    const order: number[] = [];
    const teardown = new Teardown();
    teardown.add(() => order.push(1));
    teardown.add(() => order.push(2));
    teardown.run(vi.fn());
    expect(order).toEqual([2, 1]);
  });

  it('keeps going after a cleanup throws and reports each failure', () => {
    const order: string[] = [];
    const report = vi.fn();
    const teardown = new Teardown();
    teardown.add(() => order.push('first'));
    teardown.add(() => {
      throw new Error('middle boom');
    });
    teardown.add(() => order.push('last'));
    expect(() => {
      teardown.run(report);
    }).not.toThrow();
    expect(order).toEqual(['last', 'first']);
    expect(report).toHaveBeenCalledTimes(1);
    expect(String(report.mock.calls.flat())).toContain('middle boom');
  });

  it('is idempotent: a second run does nothing', () => {
    const cleanup = vi.fn();
    const teardown = new Teardown();
    teardown.add(cleanup);
    teardown.run(vi.fn());
    teardown.run(vi.fn());
    expect(cleanup).toHaveBeenCalledTimes(1);
  });

  it('logs to console.error by default', () => {
    const spy = vi.spyOn(console, 'error').mockImplementation(() => undefined);
    const teardown = new Teardown();
    teardown.add(() => {
      throw new Error('logged');
    });
    teardown.run();
    expect(spy).toHaveBeenCalledTimes(1);
    spy.mockRestore();
  });
});
