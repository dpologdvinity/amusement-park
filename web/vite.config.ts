/**
 * @file vite.config.ts
 * @brief Vite build config. The target is `esnext` because the Emscripten ES6 module uses
 *        top-level await, which Vite's default (baseline-widely-available) target cannot emit.
 */
import { defineConfig } from 'vite';

export default defineConfig({
  build: { target: 'esnext' },
});
