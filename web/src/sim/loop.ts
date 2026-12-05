/**
 * @file loop.ts
 * @brief Fixed-step driver for the WASM physics. Each animation frame it decides how many 1 ms
 *        physics steps to run (accumulator pattern) and exposes a view interpolated between the
 *        last two step snapshots. It never integrates motion itself.
 */
import { interpolateSnapshots, type SimSnapshot } from './snapshot';

/** What the loop needs from the simulator (`CoasterSim` satisfies this). */
export interface Steppable {
  step(n: number): void;
  snapshot(): SimSnapshot;
}

/** Tolerance (in steps) so float error in the accumulator cannot swallow a step. */
const STEP_EPS = 1e-9;

export class FixedStepLoop {
  /** Physics step (s); equals the C++ `Simulator::kDt`. */
  static readonly dt = 0.001;
  /**
   * Cap on steps per frame (spiral-of-death guard). It also guarantees the two snapshots being
   * blended are at most 250 ms apart, so `interpolateSnapshots` never sees more than one lap
   * between them.
   */
  static readonly maxStepsPerFrame = 250;

  /** When true, `advance` does nothing. */
  paused = false;

  private accumulator = 0;
  private prev: SimSnapshot;
  private curr: SimSnapshot;

  constructor(
    private readonly sim: Steppable,
    private readonly trackLength: number,
  ) {
    this.curr = sim.snapshot();
    this.prev = this.curr;
  }

  /** Add `frameSeconds` of wall time and run the whole steps it covers. Bad input counts as 0. */
  advance(frameSeconds: number): void {
    if (this.paused) return;
    const frame = Number.isFinite(frameSeconds) && frameSeconds > 0 ? frameSeconds : 0;
    this.accumulator += frame;
    const due = Math.floor(this.accumulator / FixedStepLoop.dt + STEP_EPS);
    const n = Math.min(due, FixedStepLoop.maxStepsPerFrame);
    if (n < 1) return;
    this.accumulator =
      n === FixedStepLoop.maxStepsPerFrame && due > n
        ? 0 // fell behind: drop the backlog rather than chase it
        : Math.max(0, this.accumulator - n * FixedStepLoop.dt);
    if (n > 1) this.sim.step(n - 1);
    this.prev = this.sim.snapshot();
    this.sim.step(1);
    this.curr = this.sim.snapshot();
  }

  /** State to display: blend of the last two snapshots at the leftover fraction of a step. */
  view(): SimSnapshot {
    const alpha = Math.min(1, Math.max(0, this.accumulator / FixedStepLoop.dt));
    return interpolateSnapshots(this.prev, this.curr, alpha, this.trackLength);
  }

  /** Call after reset/dispatch: discard history so the view is the current snapshot. */
  resync(): void {
    this.curr = this.sim.snapshot();
    this.prev = this.curr;
    this.accumulator = 0;
  }
}
