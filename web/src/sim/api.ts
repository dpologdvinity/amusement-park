/**
 * @file api.ts
 * @brief Typed wrapper over the WebAssembly build of the physics core (wasm/coaster_api.h).
 *
 * `CoasterSim` only forwards `reset`, `dispatch` and `step` and copies results out of WASM memory;
 * all physics stays in C++. Every array it returns is a copy, so it stays valid after the module
 * grows its memory or the next `snapshot()` call.
 */
import createCoasterModule, { type CoasterModule } from '../wasm/generated/coaster.mjs';
import { decodeSnapshot, type SimSnapshot } from './snapshot';

/** Samples of the track's heartline curve, xyz packed (3 doubles per sample). */
export interface TrackSamples {
  /** Arc length of each sample (m). */
  s: Float64Array;
  /** Heartline position. */
  pos: Float64Array;
  /** Unit tangent. */
  tangent: Float64Array;
  /** Unit up. */
  up: Float64Array;
}

/** The force-zone kinds of core/include/coaster/zones.hpp. */
export type ZoneKind = 'TireDrive' | 'Chain' | 'Brake' | 'Station';

/** A force zone along the track. */
export interface ZoneRange {
  kind: ZoneKind;
  sBegin: number;
  sEnd: number;
}

/** ABI zone kind number -> name (wasm/coaster_api.h). */
const ZONE_KINDS: Readonly<Record<number, ZoneKind>> = {
  1: 'TireDrive',
  2: 'Chain',
  3: 'Brake',
  4: 'Station',
};

const SAMPLE_STRIDE = 10;
const ZONE_STRIDE = 3;
const DOUBLE_BYTES = 8;

/** Options for `CoasterSim.load`. */
export interface LoadOptions {
  /** The `.wasm` bytes; needed in Node, where the module cannot fetch its own binary. */
  wasmBinary?: Uint8Array;
}

/** Copy `count` doubles starting at byte address `ptr` out of WASM memory. */
function copyDoubles(mod: CoasterModule, ptr: number, count: number): Float64Array {
  const start = ptr / DOUBLE_BYTES;
  return mod.HEAPF64.slice(start, start + count);
}

/** Split the interleaved sample array (stride 10) into per-field arrays. */
function unpackSamples(packed: Float64Array): TrackSamples {
  const count = packed.length / SAMPLE_STRIDE;
  const samples: TrackSamples = {
    s: new Float64Array(count),
    pos: new Float64Array(3 * count),
    tangent: new Float64Array(3 * count),
    up: new Float64Array(3 * count),
  };
  for (let i = 0; i < count; i++) {
    const base = i * SAMPLE_STRIDE;
    samples.s.set(packed.subarray(base, base + 1), i);
    samples.pos.set(packed.subarray(base + 1, base + 4), 3 * i);
    samples.tangent.set(packed.subarray(base + 4, base + 7), 3 * i);
    samples.up.set(packed.subarray(base + 7, base + 10), 3 * i);
  }
  return samples;
}

/** Decode the zone table (stride 3: kind, s_begin, s_end). Throws on an unknown kind. */
function unpackZones(packed: Float64Array): ZoneRange[] {
  const zones: ZoneRange[] = [];
  for (let base = 0; base + ZONE_STRIDE <= packed.length; base += ZONE_STRIDE) {
    const code = packed[base] ?? Number.NaN;
    const kind = ZONE_KINDS[code];
    if (kind === undefined) {
      throw new Error(`unknown zone kind ${code}`);
    }
    zones.push({ kind, sBegin: packed[base + 1] ?? 0, sEnd: packed[base + 2] ?? 0 });
  }
  return zones;
}

/**
 * What the ride rules need from the simulator (R-M8); `CoasterSim` implements it and tests use a
 * fake.
 */
export interface RideSim {
  /** Put the train back in the station, undispatched. */
  reset(): void;
  /** Release the train. @returns false if ignored. */
  dispatch(): boolean;
  /** The current train state. */
  snapshot(): SimSnapshot;
}

/** One loaded ride: a WASM module instance holding the global simulator for a baked track. */
export class CoasterSim implements RideSim {
  /** Track heartline samples (copied once at load). */
  readonly trackSamples: TrackSamples;
  /** Force zones along the track. */
  readonly zones: ZoneRange[];
  /** Track length (m). */
  readonly trackLength: number;
  /** Rider heartline height above the rail plane (m); the core owns this constant. */
  readonly heartlineHeight: number;

  private constructor(private readonly mod: CoasterModule) {
    this.trackLength = mod._coaster_track_length();
    this.heartlineHeight = mod._coaster_heartline_height();
    this.trackSamples = unpackSamples(
      copyDoubles(
        mod,
        mod._coaster_track_samples(),
        SAMPLE_STRIDE * mod._coaster_track_sample_count(),
      ),
    );
    this.zones = unpackZones(
      copyDoubles(mod, mod._coaster_zones(), ZONE_STRIDE * mod._coaster_zone_count()),
    );
  }

  /**
   * Instantiate the WASM module and load a baked `.trk`.
   * @throws Error with the core's message (`coaster_last_error`) if the track is rejected.
   */
  static async load(trk: ArrayBuffer, options: LoadOptions = {}): Promise<CoasterSim> {
    const mod = await createCoasterModule(
      options.wasmBinary === undefined ? {} : { wasmBinary: options.wasmBinary },
    );
    const bytes = new Uint8Array(trk);
    const ptr = mod._malloc(Math.max(bytes.length, 1));
    if (ptr === 0) {
      throw new Error('out of memory while loading the track');
    }
    let status: number;
    try {
      mod.HEAPU8.set(bytes, ptr);
      status = mod._coaster_load(ptr, bytes.length);
    } finally {
      mod._free(ptr);
    }
    if (status !== 0) {
      throw new Error(mod.UTF8ToString(mod._coaster_last_error()));
    }
    return new CoasterSim(mod);
  }

  /** Put the train back in the station, undispatched, at t = 0. */
  reset(): void {
    this.mod._coaster_reset();
  }

  /** Release the train. @returns false if ignored (not at rest in the station, or already sent). */
  dispatch(): boolean {
    return this.mod._coaster_dispatch() === 1;
  }

  /**
   * Advance @p n fixed 1 ms physics steps. Callers cap @p n (the web loop uses 250 per frame).
   * @throws Error with the core's message (`coaster_last_error`) if a step fails, so the ride
   *         cannot freeze silently.
   */
  step(n: number): void {
    if (this.mod._coaster_step(n) !== 0) {
      throw new Error(this.mod.UTF8ToString(this.mod._coaster_last_error()));
    }
  }

  /** The current train state. */
  snapshot(): SimSnapshot {
    const ptr = this.mod._coaster_snapshot();
    const len = this.mod._coaster_snapshot_len();
    if (ptr === 0 || len === 0) {
      throw new Error('no snapshot available');
    }
    return decodeSnapshot(copyDoubles(this.mod, ptr, len));
  }
}

/**
 * Download the baked track.
 * @throws Error `${url}: HTTP ${status}` for a non-2xx response, `${url}: ${reason}` if the
 *         request itself fails.
 */
export async function fetchTrack(url: string): Promise<ArrayBuffer> {
  let response: Response;
  try {
    response = await fetch(url);
  } catch (err) {
    throw new Error(`${url}: ${err instanceof Error ? err.message : String(err)}`, { cause: err });
  }
  if (!response.ok) {
    throw new Error(`${url}: HTTP ${response.status}`);
  }
  return response.arrayBuffer();
}
