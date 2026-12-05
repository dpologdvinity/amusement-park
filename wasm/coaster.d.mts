/**
 * @file coaster.d.mts
 * @brief Type declaration for the Emscripten module built by scripts/build-wasm.sh, which copies this
 *        file next to `coaster.mjs` in web/src/wasm/generated/ so TypeScript finds it. The exports
 *        match wasm/CMakeLists.txt.
 */

/** The instantiated module: the C ABI (wasm/coaster_api.h) plus the exported runtime helpers. */
export interface CoasterModule {
  HEAPU8: Uint8Array;
  HEAPF64: Float64Array;
  UTF8ToString(ptr: number): string;
  _malloc(size: number): number;
  _free(ptr: number): void;
  _coaster_load(trk: number, len: number): number;
  _coaster_last_error(): number;
  _coaster_reset(): void;
  _coaster_dispatch(): number;
  _coaster_step(n: number): number;
  _coaster_snapshot(): number;
  _coaster_snapshot_len(): number;
  _coaster_track_sample_count(): number;
  _coaster_track_samples(): number;
  _coaster_zone_count(): number;
  _coaster_zones(): number;
  _coaster_track_length(): number;
  _coaster_heartline_height(): number;
}

/** Options Emscripten's MODULARIZE factory accepts that this app uses. */
export interface CoasterModuleOptions {
  /** The `.wasm` bytes, for runtimes (Node tests) where the module cannot fetch them itself. */
  wasmBinary?: Uint8Array;
}

/** Instantiate the module. */
declare function createCoasterModule(options?: CoasterModuleOptions): Promise<CoasterModule>;
export default createCoasterModule;
