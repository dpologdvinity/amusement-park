/**
 * @file controller.ts
 * @brief The ride rules behind the keyboard and the HUD buttons, with no DOM: which commands
 *        exist, which key triggers each, and what each does to the simulator and the loop. It only
 *        calls `reset`/`dispatch` on the sim; physics stays in C++.
 */
import type { RideSim } from '../sim/api';
import type { SimSnapshot } from '../sim/snapshot';

/** Everything the rider can ask for. */
export type Command = 'dispatch' | 'pause' | 'restart' | 'camera' | 'hud' | 'fisheye';

/** Which camera is showing. */
export type CameraMode = 'pov' | 'orbit';

/** The part of `FixedStepLoop` the rules touch. */
export interface RideLoop {
  paused: boolean;
  resync(): void;
}

/** Key (`KeyboardEvent.key`) to command; letters are matched case-insensitively. */
const KEY_COMMANDS: Readonly<Record<string, Command>> = {
  ' ': 'dispatch',
  p: 'pause',
  r: 'restart',
  c: 'camera',
  h: 'hud',
  f: 'fisheye',
};

/** The command for a key press, or null if the key is unbound. */
export function keyToCommand(key: string): Command | null {
  return KEY_COMMANDS[key.toLowerCase()] ?? null;
}

/** The slice of a `KeyboardEvent` that `keyEventToCommand` reads (so tests need no DOM). */
export interface KeyPress {
  key: string;
  ctrlKey: boolean;
  metaKey: boolean;
  altKey: boolean;
  /** The element the key went to; only its tag name is read. */
  target: EventTarget | { tagName?: string } | null;
}

/** Elements that take every key press for themselves (typing). */
const TEXT_TAGS: ReadonlySet<string> = new Set(['INPUT', 'TEXTAREA', 'SELECT']);

/** Upper-case tag name of a key press target, or '' for the window, the document or none. */
function tagOf(target: KeyPress['target']): string {
  if (target === null || !('tagName' in target)) return '';
  return typeof target.tagName === 'string' ? target.tagName.toUpperCase() : '';
}

/**
 * The page-wide shortcut for a key press, or null if the press is not ours: Ctrl/Meta/Alt
 * chords belong to the browser, typing into a text control belongs to it, and Space on a focused
 * button belongs to the button, which activates itself natively (so Space would otherwise both
 * press it and dispatch). Letter shortcuts still work from a focused button.
 */
export function keyEventToCommand(event: KeyPress): Command | null {
  if (event.ctrlKey || event.metaKey || event.altKey) return null;
  const tag = tagOf(event.target);
  if (TEXT_TAGS.has(tag)) return null;
  if (tag === 'BUTTON' && event.key === ' ') return null;
  return keyToCommand(event.key);
}

/**
 * Whether a dispatch command does something now (R-M1): the train is at rest in the station and
 * not yet sent, or the ride is complete (dispatch then resets first, so it can be ridden again).
 */
export function canDispatch(snapshot: SimSnapshot): boolean {
  return snapshot.rideComplete || (snapshot.atRestInStation && !snapshot.dispatched);
}

/** Owns the ride rules: dispatch gate, restart, pause and the view toggles. */
export class RideController {
  cameraMode: CameraMode = 'pov';
  hudVisible = true;
  fisheye = false;

  constructor(
    private readonly sim: RideSim,
    private readonly loop: RideLoop,
  ) {}

  /** Apply one command. */
  run(cmd: Command): void {
    switch (cmd) {
      case 'dispatch':
        this.dispatch();
        break;
      case 'restart':
        this.restart();
        break;
      case 'pause':
        this.loop.paused = !this.loop.paused;
        break;
      case 'camera':
        this.cameraMode = this.cameraMode === 'pov' ? 'orbit' : 'pov';
        break;
      case 'hud':
        this.hudVisible = !this.hudVisible;
        break;
      case 'fisheye':
        this.fisheye = !this.fisheye;
        break;
    }
  }

  /** Release the train if the gate allows; a finished ride is reset first. */
  private dispatch(): void {
    const snapshot = this.sim.snapshot();
    if (!canDispatch(snapshot)) {
      return;
    }
    if (snapshot.rideComplete) {
      this.sim.reset();
      this.loop.resync(); // the old state is gone whether or not the dispatch below succeeds
    }
    if (this.sim.dispatch()) {
      this.loop.resync();
    }
  }

  /** Back to the station, undispatched, and running. */
  private restart(): void {
    this.sim.reset();
    this.loop.resync();
    this.loop.paused = false;
  }
}
