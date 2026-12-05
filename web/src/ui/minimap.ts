/**
 * @file minimap.ts
 * @brief The plan-view minimap: a projection from sim (x east, y north) metres to canvas pixels
 *        (north up) and the canvas drawing of the track outline and the train marker.
 */
import { PALETTE } from '../scene/palette';
import type { TrackSamples } from '../sim/api';

/** Maps sim (x, y) in metres to canvas (column, row) in pixels. */
export type Projection = (x: number, y: number) => [number, number];

/**
 * Fit the plan view of the track into a `sizePx` square with `paddingPx` of margin on every side.
 * The scale is uniform (no stretching); the shorter dimension is centred. North is up, so a larger
 * y gives a smaller row.
 */
export function minimapProjection(
  samples: TrackSamples,
  sizePx: number,
  paddingPx: number,
): Projection {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (let i = 0; i + 1 < samples.pos.length; i += 3) {
    const x = samples.pos[i] ?? 0;
    const y = samples.pos[i + 1] ?? 0;
    minX = Math.min(minX, x);
    maxX = Math.max(maxX, x);
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);
  }
  if (!Number.isFinite(minX)) {
    minX = maxX = minY = maxY = 0; // no samples: project everything to the centre
  }
  const inner = sizePx - 2 * paddingPx;
  const extent = Math.max(maxX - minX, maxY - minY);
  const scale = extent > 0 ? inner / extent : 1;
  const originX = paddingPx + (inner - (maxX - minX) * scale) / 2;
  const originY = paddingPx + (inner - (maxY - minY) * scale) / 2;
  return (x, y) => [originX + (x - minX) * scale, originY + (maxY - y) * scale];
}

/** A palette entry as a CSS colour string. */
function css(hex: number): string {
  return `#${hex.toString(16).padStart(6, '0')}`;
}

const TRACK_COLOUR = css(PALETTE.rail);
const MARKER_COLOUR = css(PALETTE.noseYellow);
const MARKER_RIM = css(PALETTE.noseRed);
const BACKGROUND = 'rgba(0, 0, 0, 0.45)';

/** Draws the static track outline once and the moving train marker each frame. */
export class MinimapRenderer {
  private readonly outline: HTMLCanvasElement;
  private readonly project: Projection;

  constructor(
    private readonly canvas: HTMLCanvasElement,
    samples: TrackSamples,
    paddingPx: number,
  ) {
    this.project = minimapProjection(samples, canvas.width, paddingPx);
    this.outline = canvas.ownerDocument.createElement('canvas');
    this.outline.width = canvas.width;
    this.outline.height = canvas.height;
    this.drawOutline(samples);
  }

  /** Render the track outline into the cached off-screen canvas. */
  private drawOutline(samples: TrackSamples): void {
    const ctx = this.outline.getContext('2d');
    if (ctx === null) {
      return;
    }
    ctx.fillStyle = BACKGROUND;
    ctx.fillRect(0, 0, this.outline.width, this.outline.height);
    ctx.strokeStyle = TRACK_COLOUR;
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    const count = samples.pos.length / 3;
    for (let i = 0; i <= count; i++) {
      const j = i % count; // close the loop back onto sample 0
      const [col, row] = this.project(samples.pos[3 * j] ?? 0, samples.pos[3 * j + 1] ?? 0);
      if (i === 0) {
        ctx.moveTo(col, row);
      } else {
        ctx.lineTo(col, row);
      }
    }
    ctx.stroke();
  }

  /** Redraw: the cached outline plus a marker at the train's sim position (x, y). */
  draw(x: number, y: number): void {
    const ctx = this.canvas.getContext('2d');
    if (ctx === null) {
      return;
    }
    ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    ctx.drawImage(this.outline, 0, 0);
    const [col, row] = this.project(x, y);
    ctx.beginPath();
    ctx.arc(col, row, 5, 0, 2 * Math.PI);
    ctx.fillStyle = MARKER_COLOUR;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = MARKER_RIM;
    ctx.stroke();
  }
}
