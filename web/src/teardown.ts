/**
 * @file teardown.ts
 * @brief An ordered list of undo actions that always runs to the end: each cleanup is isolated,
 *        so one that throws cannot skip the others or mask the error that caused the teardown.
 */
export class Teardown {
  private cleanups: (() => void)[] = [];

  /** Register an undo action; call it right after the resource it releases exists. */
  add(cleanup: () => void): void {
    this.cleanups.push(cleanup);
  }

  /**
   * Run every registered cleanup, newest first, then forget them (a second run does nothing).
   * Failures are passed to `report` (default `console.error`) and never thrown.
   */
  run(report: (...args: unknown[]) => void = console.error): void {
    const pending = this.cleanups.reverse();
    this.cleanups = [];
    for (const cleanup of pending) {
      try {
        cleanup();
      } catch (err) {
        report('cleanup failed during teardown:', err);
      }
    }
  }
}
