/**
 * @file viewport.ts
 * @brief Remembers the last window size and devicePixelRatio so the render loop can notice a
 *        change cheaply every frame. This catches a pixel-ratio change that fires no `resize`
 *        event, such as dragging the window to a monitor with a different scale. Also owns the
 *        pixel-ratio cap: past 2x the extra pixels cost fill rate for no visible gain, so ratios
 *        above it are neither rendered nor reported as changes.
 */

/** Highest device pixel ratio the renderer uses. */
export const MAX_PIXEL_RATIO = 2;

/** The pixel ratio to render at for a display reporting @p ratio. */
export function cappedPixelRatio(ratio: number): number {
  return Math.min(ratio, MAX_PIXEL_RATIO);
}

export class ViewportWatch {
  private width = Number.NaN;
  private height = Number.NaN;
  private ratio = Number.NaN;

  /** Record the reading. @returns true if the size or the pixel ratio differs from the last one. */
  update(width: number, height: number, ratio: number): boolean {
    const capped = cappedPixelRatio(ratio);
    const changed = width !== this.width || height !== this.height || capped !== this.ratio;
    this.width = width;
    this.height = height;
    this.ratio = capped;
    return changed;
  }
}
