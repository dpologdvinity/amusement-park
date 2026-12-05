/**
 * @file playwright.config.ts
 * @brief Playwright config for the browser smoke test in e2e/. It serves the production build
 *        with `vite preview`, so the test exercises exactly what is deployed.
 */
import { defineConfig } from '@playwright/test';

export default defineConfig({
  testDir: 'e2e',
  webServer: {
    command: 'npm run build && npm run preview -- --port 4173 --strictPort',
    url: 'http://localhost:4173',
    reuseExistingServer: false,
  },
  use: { baseURL: 'http://localhost:4173' },
});
