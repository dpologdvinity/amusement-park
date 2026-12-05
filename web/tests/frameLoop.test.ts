/**
 * @file frameLoop.test.ts
 * @brief FrameLoop: reschedules after a good frame, and on a throwing frame stops, schedules
 *        nothing more and reports the error (so the page never keeps a dead canvas).
 */
import { describe, expect, it, vi } from 'vitest';
import { FrameLoop, type FrameScheduler } from '../src/frameLoop';

/** A manual scheduler: `tick` runs the one pending callback. */
function manualScheduler(): FrameScheduler & { tick(now: number): void; pending(): number } {
  const callbacks = new Map<number, (now: number) => void>();
  let next = 1;
  return {
    request(cb) {
      const id = next++;
      callbacks.set(id, cb);
      return id;
    },
    cancel(id) {
      callbacks.delete(id);
    },
    tick(now) {
      const [id, cb] = [...callbacks.entries()][0] ?? [];
      if (id === undefined || cb === undefined) throw new Error('no frame scheduled');
      callbacks.delete(id);
      cb(now);
    },
    pending: () => callbacks.size,
  };
}

describe('FrameLoop', () => {
  it('runs the body with the timestamp and schedules the next frame', () => {
    const sched = manualScheduler();
    const body = vi.fn();
    const loop = new FrameLoop(body, vi.fn(), sched);
    loop.start();
    sched.tick(16);
    sched.tick(33);
    expect(body.mock.calls).toEqual([[16], [33]]);
    expect(sched.pending()).toBe(1);
  });

  it('on a throwing frame: reports once, schedules nothing more', () => {
    const sched = manualScheduler();
    const boom = new Error('render failed');
    const body = vi.fn(() => {
      throw boom;
    });
    const onError = vi.fn();
    const loop = new FrameLoop(body, onError, sched);
    loop.start();
    sched.tick(16);
    expect(onError).toHaveBeenCalledExactlyOnceWith(boom);
    expect(sched.pending()).toBe(0);
    expect(body).toHaveBeenCalledTimes(1);
  });

  it('stop cancels the pending frame', () => {
    const sched = manualScheduler();
    const loop = new FrameLoop(vi.fn(), vi.fn(), sched);
    loop.start();
    loop.stop();
    expect(sched.pending()).toBe(0);
  });
});
