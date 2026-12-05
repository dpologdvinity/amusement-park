/**
 * @file hud.test.ts
 * @brief The HUD DOM: required element ids, readout text, button dispatch and visibility.
 * @vitest-environment jsdom
 */
import { describe, expect, it } from 'vitest';
import { Hud } from '../src/ui/hud';
import type { Command } from '../src/ui/controller';
import type { SimSnapshot } from '../src/sim/snapshot';

function snap(over: Partial<SimSnapshot> = {}): SimSnapshot {
  return {
    t: 0,
    s: 0,
    v: 32.6,
    a: 0,
    lap: 0,
    g: { vertical: 1.234, lateral: -0.05, longitudinal: 0.5 },
    activeZoneMask: 0,
    atRestInStation: false,
    dispatched: true,
    rideComplete: false,
    cars: [],
    ...over,
  };
}

describe('Hud', () => {
  it('creates #hud-speed, #hud-g, a #minimap canvas and a button per command', () => {
    const root = document.createElement('div');
    new Hud(root, () => undefined);
    expect(root.querySelector('#hud-speed')).not.toBeNull();
    expect(root.querySelector('#hud-g')).not.toBeNull();
    expect(root.querySelector('canvas#minimap')).not.toBeNull();
    for (const cmd of ['dispatch', 'pause', 'restart', 'camera', 'hud', 'fisheye']) {
      expect(root.querySelector(`button[data-command="${cmd}"]`)).not.toBeNull();
    }
  });

  it('shows speed and the three g components', () => {
    const root = document.createElement('div');
    const hud = new Hud(root, () => undefined);
    hud.update(snap(), { paused: false });
    expect(root.querySelector('#hud-speed')?.textContent).toContain('72.9');
    expect(root.querySelector('#hud-speed')?.textContent).toContain('117');
    const g = root.querySelector('#hud-g')?.textContent ?? '';
    expect(g).toContain('+1.23');
    expect(g).toContain('-0.05');
    expect(g).toContain('+0.50');
  });

  it('reports button clicks as commands', () => {
    const root = document.createElement('div');
    const seen: Command[] = [];
    new Hud(root, (cmd) => seen.push(cmd));
    root.querySelector<HTMLButtonElement>('button[data-command="restart"]')?.click();
    expect(seen).toEqual(['restart']);
  });

  it('disables Dispatch unless a dispatch would be accepted', () => {
    const root = document.createElement('div');
    const hud = new Hud(root, () => undefined);
    const button = root.querySelector<HTMLButtonElement>('button[data-command="dispatch"]');
    hud.update(snap(), { paused: false });
    expect(button?.disabled).toBe(true);
    hud.update(snap({ atRestInStation: true, dispatched: false }), { paused: false });
    expect(button?.disabled).toBe(false);
  });

  it('hides the readouts but keeps the buttons when the HUD is toggled off', () => {
    const root = document.createElement('div');
    const hud = new Hud(root, () => undefined);
    hud.setVisible(false);
    expect(root.querySelector<HTMLElement>('#hud-readouts')?.hidden).toBe(true);
    expect(root.querySelector<HTMLElement>('#hud-buttons')?.hidden).toBe(false);
  });

  it('keeps the status line visible when the HUD is hidden', () => {
    const root = document.createElement('div');
    const hud = new Hud(root, () => undefined);
    hud.update(snap({ atRestInStation: true, dispatched: false }), { paused: false });
    hud.setVisible(false);
    const status = root.querySelector<HTMLElement>('#hud-status');
    expect(status?.textContent).toContain('Ready');
    expect(status?.closest('#hud-readouts')).toBeNull();
    expect(status?.closest<HTMLElement>('[hidden]')).toBeNull();
  });

  it('dispose removes the HUD from the page', () => {
    const root = document.createElement('div');
    const hud = new Hud(root, () => undefined);
    hud.dispose();
    expect(root.childElementCount).toBe(0);
  });

  describe('accessibility', () => {
    it('makes the status line a polite live region', () => {
      const root = document.createElement('div');
      new Hud(root, () => undefined);
      const status = root.querySelector('#hud-status');
      expect(status?.getAttribute('role')).toBe('status');
      expect(status?.getAttribute('aria-live')).toBe('polite');
    });

    it('labels the minimap canvas as an image', () => {
      const root = document.createElement('div');
      new Hud(root, () => undefined);
      const map = root.querySelector('canvas#minimap');
      expect(map?.getAttribute('role')).toBe('img');
      expect(map?.getAttribute('aria-label')).toBe("Track map showing the train's position");
    });

    it('gives every button an action name and its keyboard shortcut', () => {
      const root = document.createElement('div');
      const hud = new Hud(root, () => undefined);
      const expected: Record<string, [string, string]> = {
        dispatch: ['Dispatch', 'Space'],
        pause: ['Pause', 'P'],
        restart: ['Restart', 'R'],
        camera: ['Switch camera', 'C'],
        hud: ['Toggle HUD', 'H'],
        fisheye: ['Toggle fisheye', 'F'],
      };
      for (const [command, [label, key]] of Object.entries(expected)) {
        const button = root.querySelector(`button[data-command="${command}"]`);
        expect(button?.getAttribute('aria-label')).toBe(label);
        expect(button?.getAttribute('aria-keyshortcuts')).toBe(key);
      }
      // The Pause button turns into Resume; its accessible name must follow.
      hud.update(snap(), { paused: true });
      expect(root.querySelector('button[data-command="pause"]')?.getAttribute('aria-label')).toBe(
        'Resume',
      );
    });
  });
});
