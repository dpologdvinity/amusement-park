/**
 * @file vitest.config.ts
 * @brief Vitest config: unit and integration tests run in Node. The integration test loads the
 *        real WASM module and `.trk`, and a full ride takes a few seconds, hence the long timeout.
 */
import { defineConfig } from 'vitest/config';

export default defineConfig({
  test: {
    environment: 'node',
    include: ['tests/**/*.test.ts'],
    testTimeout: 120_000,
  },
});
