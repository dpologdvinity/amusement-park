/**
 * @file main.ts
 * @brief Bootstrap: show a loading message, start the `App` (WebGL 2 check, baked track, WASM
 *        physics, scene), then show it. Any failure, at start or in a later frame, replaces the
 *        page with the full-page `#error` naming the cause; the user never sees a blank or dead
 *        canvas. `?warp=<seconds>` (screenshots only) starts the ride that far in.
 */
import { App } from './app';
import { element, showError } from './ui/errorScreen';
import { parseWarp } from './warp';

async function start(): Promise<void> {
  const root = element('app');
  await App.start(root, showError, parseWarp(window.location.search));
  root.hidden = false;
  element('loading').hidden = true;
}

start().catch(showError);
