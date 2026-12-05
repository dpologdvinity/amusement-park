/**
 * @file frameLoop.ts
 * @brief `requestAnimationFrame` driver that fails loudly: a throwing frame stops the loop,
 *        schedules nothing further and hands the error to a callback, so a bug in rendering can
 *        never leave a frozen canvas that silently repeats the exception every frame.
 */

/** The browser's frame scheduler; injectable so tests can drive frames by hand. */
export interface FrameScheduler {
  request(callback: (nowMs: number) => void): number;
  cancel(id: number): void;
}

/** The real scheduler. */
const BROWSER_SCHEDULER: FrameScheduler = {
  request: (callback) => requestAnimationFrame(callback),
  cancel: (id) => {
    cancelAnimationFrame(id);
  },
};

export class FrameLoop {
  private id: number | null = null;
  private running = false;

  /**
   * @param body      one frame's work, given the timestamp (ms)
   * @param onError   called once if `body` throws; the loop is already stopped
   * @param scheduler frame scheduler (defaults to requestAnimationFrame)
   */
  constructor(
    private readonly body: (nowMs: number) => void,
    private readonly onError: (err: unknown) => void,
    private readonly scheduler: FrameScheduler = BROWSER_SCHEDULER,
  ) {}

  /** Schedule the first frame. */
  start(): void {
    if (this.running) return;
    this.running = true;
    this.id = this.scheduler.request(this.tick);
  }

  /** Cancel the pending frame; no further frames run. */
  stop(): void {
    this.running = false;
    if (this.id !== null) {
      this.scheduler.cancel(this.id);
      this.id = null;
    }
  }

  private readonly tick = (nowMs: number): void => {
    this.id = null;
    try {
      this.body(nowMs);
    } catch (err) {
      this.running = false;
      this.onError(err);
      return;
    }
    if (this.running) {
      this.id = this.scheduler.request(this.tick);
    }
  };
}
