/**
 * @file screenshot.mjs
 * @brief `npm run screenshot`: capture the README image `docs/images/ride-pov.png` (1280x720, POV
 *        camera at the top of the lift hill) from the production build.
 *
 * It serves `dist/` with `vite preview` and opens the page with `?warp=78`, which dispatches the
 * train and fast-forwards the simulation 78 s (the lift crest, just before the first drop; see
 * src/warp.ts). WebGL runs in software (SwiftShader), the same as the e2e test. Run
 * `npm run build` first; the npm script does.
 */
import { mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { chromium } from '@playwright/test';
import { preview } from 'vite';

const PORT = 4174;
const WARP_SECONDS = 78;
const OUT = fileURLToPath(new URL('../../docs/images/ride-pov.png', import.meta.url));

/** Poll until the preview server answers. */
async function waitForServer(url) {
    for (let i = 0; i < 100; i++) {
        try {
            if ((await fetch(url)).ok) return;
        } catch {
            // not up yet
        }
        await new Promise((resolve) => setTimeout(resolve, 200));
    }
    throw new Error(`preview server did not start at ${url}`);
}

const server = await preview({ preview: { port: PORT, strictPort: true } });
try {
    const base = `http://localhost:${PORT}/`;
    await waitForServer(base);
    const browser = await chromium.launch({
        args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
    });
    try {
        const page = await browser.newPage({ viewport: { width: 1280, height: 720 } });
        await page.goto(`${base}?warp=${WARP_SECONDS}`);
        await page.locator('#hud-speed').waitFor({ timeout: 60_000 });
        // Wait for the warped state to show (speed above 0), then for one more rendered frame.
        await page.waitForFunction(
            "parseFloat(document.querySelector('#hud-speed')?.textContent ?? '0') > 0",
            undefined,
            { timeout: 60_000 },
        );
        await page.evaluate(
            'new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve)))',
        );
        mkdirSync(fileURLToPath(new URL('../../docs/images/', import.meta.url)), {
            recursive: true,
        });
        await page.screenshot({ path: OUT });
        console.log(`wrote ${OUT}`);
    } finally {
        await browser.close();
    }
} finally {
    await server.close();
}
