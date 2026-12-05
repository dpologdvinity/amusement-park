/**
 * @file hud.ts
 * @brief The HUD overlay (spec 6.4): speed in mph and km/h (`#hud-speed`), the three g components
 *        (`#hud-g`), a status line, the plan-view minimap (`#minimap`) and a button bar with the
 *        same commands as the keyboard. It is DOM only; the ride rules live in `controller.ts`.
 *        All styling is in `hud.css`.
 */
import type { SimSnapshot } from '../sim/snapshot';
import type { TrackSamples } from '../sim/api';
import { canDispatch, type Command } from './controller';
import { formatG, formatSpeed } from './format';
import { MinimapRenderer } from './minimap';
import './hud.css';

/** Minimap canvas resolution (square, CSS scales it) and its margin. */
const MINIMAP_SIZE = 360;
const MINIMAP_PADDING = 18;

/**
 * Button bar contents: command, visible label, the accessible name (`aria-label`, the action
 * rather than the terse label) and the key that does the same (`aria-keyshortcuts`).
 */
const BUTTONS: readonly { command: Command; label: string; name: string; key: string }[] = [
  { command: 'dispatch', label: 'Dispatch', name: 'Dispatch', key: 'Space' },
  { command: 'pause', label: 'Pause', name: 'Pause', key: 'P' },
  { command: 'restart', label: 'Restart', name: 'Restart', key: 'R' },
  { command: 'camera', label: 'Camera', name: 'Switch camera', key: 'C' },
  { command: 'hud', label: 'HUD', name: 'Toggle HUD', key: 'H' },
  { command: 'fisheye', label: 'Fisheye', name: 'Toggle fisheye', key: 'F' },
];

/** Per-frame inputs the snapshot does not carry. */
export interface HudState {
  paused: boolean;
}

/** Create an element with an optional id and text. */
function make<K extends keyof HTMLElementTagNameMap>(
  parent: HTMLElement,
  tag: K,
  id?: string,
): HTMLElementTagNameMap[K] {
  const el = parent.ownerDocument.createElement(tag);
  if (id !== undefined) el.id = id;
  parent.append(el);
  return el;
}

export class Hud {
  private readonly container: HTMLElement;
  private readonly readouts: HTMLElement;
  private readonly speed: HTMLElement;
  private readonly g: { vertical: HTMLElement; lateral: HTMLElement; longitudinal: HTMLElement };
  private readonly status: HTMLElement;
  private readonly buttons = new Map<Command, HTMLButtonElement>();
  private minimap: MinimapRenderer | null = null;
  private readonly minimapCanvas: HTMLCanvasElement;
  private readonly onClick: (event: Event) => void;
  private readonly bar: HTMLElement;
  private readonly pauseLabel: Text;

  /**
   * @param root      element to append the HUD to
   * @param onCommand called when a button is pressed
   */
  constructor(root: HTMLElement, onCommand: (cmd: Command) => void) {
    this.container = make(root, 'div', 'hud');
    this.readouts = make(this.container, 'div', 'hud-readouts');

    this.speed = make(make(this.readouts, 'div'), 'div', 'hud-speed');
    const gBox = make(this.readouts, 'div');
    const gRow = make(gBox, 'div', 'hud-g');
    this.g = {
      vertical: make(gRow, 'span'),
      lateral: make(gRow, 'span'),
      longitudinal: make(gRow, 'span'),
    };

    this.minimapCanvas = make(this.container, 'canvas', 'minimap');
    this.minimapCanvas.width = MINIMAP_SIZE;
    this.minimapCanvas.height = MINIMAP_SIZE;
    this.minimapCanvas.setAttribute('role', 'img');
    this.minimapCanvas.setAttribute('aria-label', "Track map showing the train's position");

    // The status line and the buttons stay visible when the readouts are hidden (H).
    const bottom = make(this.container, 'div', 'hud-bottom');
    this.status = make(bottom, 'div', 'hud-status');
    this.status.setAttribute('role', 'status'); // announce "Ready" / "Paused" changes
    this.status.setAttribute('aria-live', 'polite');
    this.bar = make(bottom, 'div', 'hud-buttons');
    this.pauseLabel = root.ownerDocument.createTextNode('Pause');
    for (const { command, label, name, key } of BUTTONS) {
      const button = make(this.bar, 'button');
      button.type = 'button';
      button.dataset['command'] = command;
      button.setAttribute('aria-label', name);
      button.setAttribute('aria-keyshortcuts', key);
      button.append(command === 'pause' ? this.pauseLabel : label);
      make(button, 'kbd').textContent = key;
      this.buttons.set(command, button);
    }
    this.onClick = (event: Event): void => {
      const target = event.target;
      if (!(target instanceof Element)) return;
      const button = target.closest('button');
      const entry = BUTTONS.find((b) => b.command === button?.dataset['command']);
      if (button === null || entry === undefined) return;
      // A pointer click leaves focus on the button, where the next Space would press it again
      // instead of dispatching, so drop it. A keyboard activation (detail 0) keeps its focus.
      if (event instanceof MouseEvent && event.detail > 0) button.blur();
      onCommand(entry.command);
    };
    this.bar.addEventListener('click', this.onClick);
  }

  /** Give the minimap the track outline to draw (call once the samples are known). */
  setTrack(samples: TrackSamples): void {
    this.minimap = new MinimapRenderer(this.minimapCanvas, samples, MINIMAP_PADDING);
  }

  /** Show or hide the readouts and the minimap; the button bar stays so HUD can be toggled back. */
  setVisible(visible: boolean): void {
    this.readouts.hidden = !visible;
    this.minimapCanvas.hidden = !visible;
  }

  /** Reflect the camera, fisheye and HUD toggles on their buttons. */
  setToggles(state: { orbit: boolean; fisheye: boolean; hud: boolean }): void {
    this.press('camera', state.orbit);
    this.press('fisheye', state.fisheye);
    this.press('hud', state.hud);
  }

  private press(command: Command, pressed: boolean): void {
    this.buttons.get(command)?.setAttribute('aria-pressed', String(pressed));
  }

  /**
   * Refresh the readouts from the displayed state.
   * @param snapshot the interpolated view
   * @param posXY    the lead car's sim (x, y) for the minimap marker, if known
   */
  update(snapshot: SimSnapshot, state: HudState, posXY?: readonly [number, number]): void {
    const { mph, kmh } = formatSpeed(snapshot.v);
    this.speed.replaceChildren(`${mph} mph `, this.small(`${kmh} km/h`));
    this.g.vertical.textContent = `Vert ${formatG(snapshot.g.vertical)} g`;
    this.g.lateral.textContent = `Lat ${formatG(snapshot.g.lateral)} g`;
    this.g.longitudinal.textContent = `Long ${formatG(snapshot.g.longitudinal)} g`;

    const dispatchable = canDispatch(snapshot);
    const dispatchButton = this.buttons.get('dispatch');
    if (dispatchButton !== undefined) dispatchButton.disabled = !dispatchable;
    this.pauseLabel.data = state.paused ? 'Resume' : 'Pause';
    this.buttons.get('pause')?.setAttribute('aria-label', this.pauseLabel.data);
    this.status.textContent = state.paused
      ? 'Paused'
      : snapshot.rideComplete
        ? 'Ride complete: Space to ride again'
        : dispatchable
          ? 'Ready: Space to dispatch'
          : '';

    if (posXY !== undefined && this.minimap !== null && !this.minimapCanvas.hidden) {
      this.minimap.draw(posXY[0], posXY[1]);
    }
  }

  private small(text: string): HTMLElement {
    const el = this.container.ownerDocument.createElement('small');
    el.textContent = text;
    return el;
  }

  /** Remove the HUD from the page. */
  dispose(): void {
    this.bar.removeEventListener('click', this.onClick);
    this.container.remove();
  }
}
