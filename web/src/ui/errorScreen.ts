/**
 * @file errorScreen.ts
 * @brief The full-page error screen (`#error` in index.html). It names the cause and hides the
 *        loading message and the app, so a failure never leaves a blank or dead canvas.
 */

/** Look up a page element by id. @throws Error if index.html lacks it. */
export function element(id: string): HTMLElement {
  const found = document.getElementById(id);
  if (found === null) {
    throw new Error(`index.html has no #${id}`);
  }
  return found;
}

/** Replace the page with the error screen. */
export function showError(err: unknown): void {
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
