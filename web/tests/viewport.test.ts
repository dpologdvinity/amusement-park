/**
 * @file viewport.test.ts
 * @brief ViewportWatch notices a size OR devicePixelRatio change, including a ratio change with no
 *        resize event (dragging the window to another monitor).
 */
import { describe, expect, it } from 'vitest';
import { cappedPixelRatio, MAX_PIXEL_RATIO, ViewportWatch } from '../src/viewport';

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

  it('ignores ratio changes above the cap, since the renderer cannot tell them apart', () => {
    const watch = new ViewportWatch();
    watch.update(800, 600, 3);
    expect(watch.update(800, 600, 2.5)).toBe(false);
    expect(watch.update(800, 600, 1.5)).toBe(true);
  });
});

describe('cappedPixelRatio', () => {
  it('caps at 2 and leaves lower ratios alone', () => {
    expect(MAX_PIXEL_RATIO).toBe(2);
    expect(cappedPixelRatio(3)).toBe(2);
    expect(cappedPixelRatio(2)).toBe(2);
    expect(cappedPixelRatio(1.25)).toBe(1.25);
  });
});
