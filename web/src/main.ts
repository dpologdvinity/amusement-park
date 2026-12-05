/**
 * @file main.ts
 * @brief Bootstrap: show a loading message, start the `App` (WebGL check, baked track, WASM
 *        physics, scene), then show it. Any failure replaces the page with the full-page `#error` naming the cause;
 *        the user never sees a blank canvas.
 */
import { App } from './app';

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
  const root = element('app');
  await App.start(root);
  root.hidden = false;
  element('loading').hidden = true;
}

start().catch(showError);
