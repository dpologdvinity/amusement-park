/**
 * @file viewport.test.ts
 * @brief ViewportWatch notices a size OR devicePixelRatio change, including a ratio change with no
 *        resize event (dragging the window to another monitor).
 */
import { describe, expect, it } from 'vitest';
import { ViewportWatch } from '../src/viewport';

describe('ViewportWatch', () => {
  it('reports the first reading as a change', () => {
    expect(new ViewportWatch().update(800, 600, 1)).toBe(true);
  });

  it('reports no change for an identical reading', () => {
    const watch = new ViewportWatch();
    watch.update(800, 600, 1);
    expect(watch.update(800, 600, 1)).toBe(false);
  });

  it('reports a size change', () => {
    const watch = new ViewportWatch();
    watch.update(800, 600, 1);
    expect(watch.update(801, 600, 1)).toBe(true);
    expect(watch.update(801, 601, 1)).toBe(true);
  });

  it('reports a pixel-ratio change with the same size', () => {
    const watch = new ViewportWatch();
    watch.update(800, 600, 1);
    expect(watch.update(800, 600, 2)).toBe(true);
    expect(watch.update(800, 600, 2)).toBe(false);
  });
});
