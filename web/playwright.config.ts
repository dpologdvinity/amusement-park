/**
 * @file playwright.config.ts
 * @brief Playwright config for the browser smoke test in e2e/. It serves the production build
 *        with `vite preview`, so the test exercises exactly what is deployed.
 *
 * Chromium renders WebGL in software (SwiftShader), which works on machines and CI runners
 * without a GPU but draws under 1 frame per second, so the viewport is kept small. The same
 * launch arguments are used by `scripts/screenshot.mjs`.
 */
import { defineConfig } from '@playwright/test';

export default defineConfig({
  testDir: 'e2e',
  timeout: 180_000,
  // One retry on CI: a software-rendered WebGL page occasionally stalls on a loaded runner.
  retries: process.env['CI'] === undefined ? 0 : 1,
  reporter: process.env['CI'] === undefined ? 'list' : [['list'], ['github']],
  webServer: {
    // CI has already built dist/ in an earlier step; locally, always serve a fresh build.
    command: `${process.env['CI'] === undefined ? 'npm run build && ' : ''}npm run preview -- --port 4173 --strictPort`,
    url: 'http://localhost:4173',
    reuseExistingServer: false,
    timeout: 120_000,
  },
  use: {
    baseURL: 'http://localhost:4173',
    viewport: { width: 640, height: 360 },
    launchOptions: { args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] },
  },
});
