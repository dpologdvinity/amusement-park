/**
 * @file main.ts
 * @brief Bootstrap: show a loading message, load the baked track and the WASM physics, then show
 *        the app. Any failure replaces the page with the full-page `#error` naming the cause;
 *        the user never sees a blank canvas.
 */
import { CoasterSim, fetchTrack } from './sim/api';

const TRACK_URL = 'ride-of-steel.trk';

function element(id: string): HTMLElement {
  const found = document.getElementById(id);
  if (found === null) {
    throw new Error(`index.html has no #${id}`);
  }
  return found;
}

/** Replace the page with the error screen. */
function showError(err: unknown): void {
  const message = err instanceof Error ? err.message : String(err);
  const box = element('error');
  const title = document.createElement('strong');
  title.textContent = 'The ride could not start';
  const detail = document.createElement('code');
  detail.textContent = message;
  box.replaceChildren(title, detail);
  box.hidden = false;
  element('loading').hidden = true;
  element('app').hidden = true;
}

async function start(): Promise<void> {
  const sim = await CoasterSim.load(await fetchTrack(TRACK_URL));
  sim.reset();
  const app = element('app');
  app.textContent = `Track loaded: ${sim.trackLength.toFixed(0)} m, ${sim.zones.length} zones.`;
  app.hidden = false;
  element('loading').hidden = true;
}

start().catch(showError);
