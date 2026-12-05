/**
 * @file warp.ts
 * @brief The `?warp=<seconds>` page option, used only by `npm run screenshot`: dispatch the train
 *        and fast-forward the simulation, so a capture can start at the lift crest without waiting
 *        minutes for a software-rendered browser to ride there. It only calls the sim's own
 *        `reset`/`dispatch`/`step`; it never changes the physics.
 */
import type { RideSim } from './sim/api';

/** Longest warp accepted (s); a lap takes about two minutes, so this is generous. */
export const MAX_WARP_SECONDS = 300;

/**
 * Steps per `step` call (5 s of physics). The page yields to the event loop between chunks, so it
 * is blocked for one chunk at a time, not for the whole warp.
 */
const STEPS_PER_CHUNK = 5000;
/** Physics step (s); equals the C++ `Simulator::kDt` (`FixedStepLoop.dt`). */
const DT = 0.001;

/**
 * Read `warp` from a URL query string.
 * @returns seconds in (0, MAX_WARP_SECONDS], or null if absent or not such a number
 */
export function parseWarp(search: string): number | null {
  const raw = new URLSearchParams(search).get('warp');
  if (raw === null || raw.trim() === '') return null;
  const seconds = Number(raw);
  return Number.isFinite(seconds) && seconds > 0 && seconds <= MAX_WARP_SECONDS ? seconds : null;
}

/**
 * Reset, dispatch and run `seconds` of simulated time (rounded to whole 1 ms steps), yielding to
 * the event loop (`setTimeout(0)`) after each chunk so the page stays responsive.
 */
export async function warpSim(
  sim: Pick<RideSim, 'reset' | 'dispatch'> & { step(n: number): void },
  seconds: number,
): Promise<void> {
  sim.reset();
  sim.dispatch();
  let remaining = Math.round(seconds / DT);
  while (remaining > 0) {
    const n = Math.min(remaining, STEPS_PER_CHUNK);
    sim.step(n);
    remaining -= n;
    await new Promise<void>((resolve) => setTimeout(resolve, 0));
  }
}
