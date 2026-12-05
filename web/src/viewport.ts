/**
 * @file viewport.ts
 * @brief Remembers the last window size and devicePixelRatio so the render loop can notice a
 *        change cheaply every frame. This catches a pixel-ratio change that fires no `resize`
 *        event, such as dragging the window to a monitor with a different scale.
 */
export class ViewportWatch {
  private width = Number.NaN;
  private height = Number.NaN;
  private ratio = Number.NaN;

  /** Record the reading. @returns true if the size or the pixel ratio differs from the last one. */
  update(width: number, height: number, ratio: number): boolean {
    const changed = width !== this.width || height !== this.height || ratio !== this.ratio;
    this.width = width;
    this.height = height;
    this.ratio = ratio;
    return changed;
  }
}
