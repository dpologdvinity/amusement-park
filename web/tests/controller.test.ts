/**
 * @file controller.test.ts
 * @brief RideController rules against a fake RideSim: the dispatch gate (R-M1), restart, pause and
 *        the toggles, plus the keyboard map.
 */
import { describe, expect, it } from 'vitest';
import { keyEventToCommand, keyToCommand, RideController, canDispatch } from '../src/ui/controller';
import type { RideSim } from '../src/sim/api';
import type { SimSnapshot } from '../src/sim/snapshot';

/** A fake simulator whose state machine mirrors the C ABI's dispatch/reset contract. */
class FakeSim implements RideSim {
  atRest = true;
  dispatched = false;
  complete = false;
  resets = 0;
  dispatches = 0;

  /** When true, dispatch() refuses even from the station (e.g. the core rejects it). */
  refuse = false;

  reset(): void {
    events.push('reset');
    this.resets++;
    this.atRest = true;
    this.dispatched = false;
    this.complete = false;
  }

  dispatch(): boolean {
    events.push('dispatch');
    if (this.refuse || !this.atRest || this.dispatched) return false;
    this.dispatches++;
    this.dispatched = true;
    this.atRest = false;
    return true;
  }

  snapshot(): SimSnapshot {
    return {
      t: 0,
      s: 0,
      v: 0,
      a: 0,
      lap: 0,
      g: { vertical: 1, lateral: 0, longitudinal: 0 },
      activeZoneMask: 0,
      atRestInStation: this.atRest,
      dispatched: this.dispatched,
      rideComplete: this.complete,
      cars: [],
    };
  }
}

/** Shared call log, so tests can assert the ORDER of sim and loop calls. */
const events: string[] = [];

/** A fake loop recording resyncs. */
class FakeLoop {
  paused = false;
  resyncs = 0;
  resync(): void {
    this.resyncs++;
    events.push('resync');
  }
}

function make(): { sim: FakeSim; loop: FakeLoop; ctl: RideController } {
  events.length = 0;
  const sim = new FakeSim();
  const loop = new FakeLoop();
  return { sim, loop, ctl: new RideController(sim, loop) };
}

describe('RideController dispatch', () => {
  it('dispatches from the station and resyncs the loop', () => {
    const { sim, loop, ctl } = make();
    ctl.run('dispatch');
    expect(sim.dispatches).toBe(1);
    expect(loop.resyncs).toBe(1);
  });

  it('ignores dispatch while the train is moving (Review Focus 3)', () => {
    const { sim, loop, ctl } = make();
    ctl.run('dispatch');
    ctl.run('dispatch');
    ctl.run('dispatch');
    expect(sim.dispatches).toBe(1);
    expect(loop.resyncs).toBe(1);
  });

  it('ignores dispatch when stopped but not in the station', () => {
    const { sim, ctl } = make();
    sim.atRest = false;
    ctl.run('dispatch');
    expect(sim.dispatches).toBe(0);
  });

  it('dispatches once after a restart', () => {
    const { sim, ctl } = make();
    ctl.run('dispatch');
    ctl.run('restart');
    ctl.run('dispatch');
    ctl.run('dispatch');
    expect(sim.dispatches).toBe(2);
  });

  it('resets then dispatches when the ride is complete (R-M1)', () => {
    const { sim, loop, ctl } = make();
    sim.dispatched = true;
    sim.complete = true;
    sim.atRest = true;
    ctl.run('dispatch');
    expect(sim.resets).toBe(1);
    expect(sim.dispatches).toBe(1);
    expect(loop.resyncs).toBe(2);
    expect(events).toEqual(['reset', 'resync', 'dispatch', 'resync']);
  });

  it('resyncs after the reset even when the dispatch that follows is refused', () => {
    const { sim, ctl } = make();
    sim.dispatched = true;
    sim.complete = true;
    sim.refuse = true;
    ctl.run('dispatch');
    expect(events).toEqual(['reset', 'resync', 'dispatch']);
  });

  it('canDispatch matches the gate', () => {
    const { sim } = make();
    expect(canDispatch(sim.snapshot())).toBe(true);
    sim.dispatched = true;
    expect(canDispatch(sim.snapshot())).toBe(false);
    sim.complete = true;
    expect(canDispatch(sim.snapshot())).toBe(true);
  });
});

describe('RideController restart and pause', () => {
  it('restart mid-ride resets, resyncs and unpauses', () => {
    const { sim, loop, ctl } = make();
    ctl.run('dispatch');
    ctl.run('pause');
    expect(loop.paused).toBe(true);
    ctl.run('restart');
    expect(sim.resets).toBe(1);
    expect(sim.dispatched).toBe(false);
    expect(loop.paused).toBe(false);
    expect(loop.resyncs).toBe(2);
  });

  it('pause toggles loop.paused', () => {
    const { loop, ctl } = make();
    ctl.run('pause');
    expect(loop.paused).toBe(true);
    ctl.run('pause');
    expect(loop.paused).toBe(false);
  });
});

describe('RideController toggles', () => {
  it('starts in POV with the HUD shown and fisheye off', () => {
    const { ctl } = make();
    expect(ctl.cameraMode).toBe('pov');
    expect(ctl.hudVisible).toBe(true);
    expect(ctl.fisheye).toBe(false);
  });

  it('toggles camera, hud and fisheye', () => {
    const { ctl } = make();
    ctl.run('camera');
    expect(ctl.cameraMode).toBe('orbit');
    ctl.run('camera');
    expect(ctl.cameraMode).toBe('pov');
    ctl.run('hud');
    expect(ctl.hudVisible).toBe(false);
    ctl.run('fisheye');
    expect(ctl.fisheye).toBe(true);
    ctl.run('fisheye');
    expect(ctl.fisheye).toBe(false);
  });
});

describe('keyToCommand', () => {
  it('maps Space, P, R, C, H and F, case-insensitively', () => {
    expect(keyToCommand(' ')).toBe('dispatch');
    expect(keyToCommand('p')).toBe('pause');
    expect(keyToCommand('P')).toBe('pause');
    expect(keyToCommand('r')).toBe('restart');
    expect(keyToCommand('C')).toBe('camera');
    expect(keyToCommand('h')).toBe('hud');
    expect(keyToCommand('F')).toBe('fisheye');
  });

  it('returns null for other keys', () => {
    expect(keyToCommand('x')).toBeNull();
    expect(keyToCommand('Enter')).toBeNull();
    expect(keyToCommand('')).toBeNull();
  });
});

describe('keyEventToCommand', () => {
  const key = (
    name: string,
    over: Partial<Parameters<typeof keyEventToCommand>[0]> = {},
  ): Parameters<typeof keyEventToCommand>[0] => ({
    key: name,
    ctrlKey: false,
    metaKey: false,
    altKey: false,
    target: { tagName: 'BODY' },
    ...over,
  });

  it('maps a plain key press on the page', () => {
    expect(keyEventToCommand(key(' '))).toBe('dispatch');
    expect(keyEventToCommand(key('c'))).toBe('camera');
    expect(keyEventToCommand(key(' ', { target: null }))).toBe('dispatch');
  });

  it('ignores presses with Ctrl, Meta or Alt held', () => {
    expect(keyEventToCommand(key('r', { ctrlKey: true }))).toBeNull();
    expect(keyEventToCommand(key('r', { metaKey: true }))).toBeNull();
    expect(keyEventToCommand(key('r', { altKey: true }))).toBeNull();
  });

  it('leaves Space to a focused button, which activates itself natively', () => {
    expect(keyEventToCommand(key(' ', { target: { tagName: 'BUTTON' } }))).toBeNull();
  });

  it('still takes the letter shortcuts from a focused button', () => {
    expect(keyEventToCommand(key('c', { target: { tagName: 'BUTTON' } }))).toBe('camera');
  });

  it('ignores every key typed into an input, textarea or select', () => {
    for (const tagName of ['INPUT', 'TEXTAREA', 'SELECT']) {
      expect(keyEventToCommand(key(' ', { target: { tagName } }))).toBeNull();
      expect(keyEventToCommand(key('r', { target: { tagName } }))).toBeNull();
    }
  });
});
