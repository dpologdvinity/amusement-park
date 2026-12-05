/**
 * @file main.ts
 * @brief Bootstrap: show a loading message, start the `App` (WebGL 2 check, baked track, WASM
 *        physics, scene), then show it. Any failure, at start or in a later frame, replaces the
 *        page with the full-page `#error` naming the cause; the user never sees a blank or dead
 *        canvas.
 */
import { App } from './app';
import { element, showError } from './ui/errorScreen';

async function start(): Promise<void> {
  const root = element('app');
  await App.start(root, showError);
  root.hidden = false;
  element('loading').hidden = true;
}

start().catch(showError);
