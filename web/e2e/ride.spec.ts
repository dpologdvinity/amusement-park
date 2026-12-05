/**
 * @file ride.spec.ts
 * @brief Browser smoke test of the production build: the page boots with no console errors,
 *        dispatching sends the train out of the station, and the camera key toggles cleanly.
 *
 * WebGL runs through SwiftShader (software), which renders under 1 frame per second, so this does
 * not ride the circuit; the full ride is covered by the Node integration test.
 */
import { expect, test, type ConsoleMessage, type Page } from '@playwright/test';

/** Collect everything the page reports as an error (console errors and uncaught exceptions). */
function watchErrors(page: Page): string[] {
  const errors: string[] = [];
  page.on('console', (msg: ConsoleMessage) => {
    if (msg.type() === 'error') errors.push(`console: ${msg.text()}`);
  });
  page.on('pageerror', (err) => {
    errors.push(`pageerror: ${err.message}`);
  });
  return errors;
}

test('boots, dispatches on Space and toggles the camera without errors', async ({ page }) => {
  const errors = watchErrors(page);
  await page.goto('/');

  const speed = page.locator('#hud-speed');
  await expect(speed).toBeAttached({ timeout: 60_000 });
  await expect(page.locator('#error')).toBeHidden();
  await expect(page.locator('#ride-canvas')).toBeVisible();

  // At rest in the station: 0 mph until dispatch.
  await page.keyboard.press('Space');
  await expect
    .poll(async () => parseFloat((await speed.textContent()) ?? '0'), {
      timeout: 60_000,
      intervals: [1000],
      message: 'speed readout stays at zero after Space',
    })
    .toBeGreaterThan(0);

  const camera = page.locator('button[data-command="camera"]');
  await page.keyboard.press('c');
  await expect(camera).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('c');
  await expect(camera).toHaveAttribute('aria-pressed', 'false');

  await expect(page.locator('#error')).toBeHidden();
  expect(errors).toEqual([]);
});
