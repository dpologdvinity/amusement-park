/**
 * @file snapshot.ts
 * @brief Decoding of the C ABI snapshot buffer (wasm/coaster_api.h) and interpolation between two
 *        consecutive snapshots for display. This is the only arithmetic TypeScript does on the
 *        train state: it never integrates motion, it only blends two states the physics produced.
 *
 * Coordinates are the simulator's (metres, x = east, y = north, z = up); conversion to the
 * renderer's axes lives in one place, `scene/coords.ts`.
 */

/** A 3-vector in simulator coordinates. */
export type Vec3 = readonly [number, number, number];

/** Pose of one car's heartline point: position, unit tangent and unit up. */
export interface CarPose {
  pos: Vec3;
  tangent: Vec3;
  up: Vec3;
}

/** The train state at one physics step. */
export interface SimSnapshot {
  /** Simulated time (s). */
  t: number;
  /** Arc length of the lead car along the track (m), in [0, trackLength). */
  s: number;
  /** Speed along the track (m/s). */
  v: number;
  /** Acceleration along the track (m/s^2). */
  a: number;
  /** Completed laps since reset. */
  lap: number;
  /** Rider g components at the lead car's heartline. */
  g: { vertical: number; lateral: number; longitudinal: number };
  /** Bit `kind` set for each force zone acting on the train (Station = bit 4). */
  activeZoneMask: number;
  /** Lead car in a Station zone and nearly still. */
  atRestInStation: boolean;
  /** Released since the last reset. */
  dispatched: boolean;
  /** A lap done and stopped in the station for the required time. */
  rideComplete: boolean;
  /** Car poses, lead car first. */
  cars: CarPose[];
}

/** Doubles before the first car in the buffer (COASTER_SNAP_HEADER). */
const HEADER = 13;
/** Doubles per car (COASTER_SNAP_CAR_STRIDE). */
const CAR_STRIDE = 9;

/** Indices into the buffer (COASTER_SNAP_*). */
const enum Field {
  T = 0,
  S = 1,
  V = 2,
  A = 3,
  Lap = 4,
  GVertical = 5,
  GLateral = 6,
  GLongitudinal = 7,
  ActiveZoneMask = 8,
  AtRestInStation = 9,
  Dispatched = 10,
  CarCount = 11,
  RideComplete = 12,
}

/** Read `buf[index]`; the length was validated, so a missing value is a programming error. */
function at(buf: Float64Array, index: number): number {
  const value = buf[index];
  if (value === undefined) {
    throw new Error(`snapshot index ${index} out of range`);
  }
  return value;
}

function vec3(buf: Float64Array, index: number): Vec3 {
  return [at(buf, index), at(buf, index + 1), at(buf, index + 2)];
}

/**
 * Decode an ABI snapshot buffer.
 * @throws Error if the length is not `13 + 9 * car_count`.
 */
export function decodeSnapshot(buf: Float64Array): SimSnapshot {
  if (buf.length < HEADER) {
    throw new Error(`snapshot length ${buf.length} is shorter than the ${HEADER}-double header`);
  }
  const carCount = at(buf, Field.CarCount);
  const expected = HEADER + CAR_STRIDE * carCount;
  if (!Number.isInteger(carCount) || carCount < 0 || buf.length !== expected) {
    throw new Error(`snapshot length ${buf.length} does not match ${carCount} cars (${expected})`);
  }
  const cars: CarPose[] = [];
  for (let i = 0; i < carCount; i++) {
    const base = HEADER + CAR_STRIDE * i;
    cars.push({ pos: vec3(buf, base), tangent: vec3(buf, base + 3), up: vec3(buf, base + 6) });
  }
  return {
    t: at(buf, Field.T),
    s: at(buf, Field.S),
    v: at(buf, Field.V),
    a: at(buf, Field.A),
    lap: at(buf, Field.Lap),
    g: {
      vertical: at(buf, Field.GVertical),
      lateral: at(buf, Field.GLateral),
      longitudinal: at(buf, Field.GLongitudinal),
    },
    activeZoneMask: at(buf, Field.ActiveZoneMask),
    atRestInStation: at(buf, Field.AtRestInStation) !== 0,
    dispatched: at(buf, Field.Dispatched) !== 0,
    rideComplete: at(buf, Field.RideComplete) !== 0,
    cars,
  };
}

function lerp(x: number, y: number, alpha: number): number {
  return x + (y - x) * alpha;
}

function lerpVec(x: Vec3, y: Vec3, alpha: number): Vec3 {
  return [lerp(x[0], y[0], alpha), lerp(x[1], y[1], alpha), lerp(x[2], y[2], alpha)];
}

/** Normalised lerp; falls back to `fallback` when the blend is degenerate (opposite vectors). */
function nlerp(x: Vec3, y: Vec3, alpha: number, fallback: Vec3): Vec3 {
  const mix = lerpVec(x, y, alpha);
  const len = Math.hypot(mix[0], mix[1], mix[2]);
  return len < 1e-12 ? fallback : [mix[0] / len, mix[1] / len, mix[2] / len];
}

/**
 * Blend two consecutive snapshots: @p alpha 0 gives @p a, 1 gives @p b. Scalars and positions are
 * lerped, tangent and up are normalised-lerped; booleans, lap and zone mask come from @p b.
 * Across the lap seam (`b.lap > a.lap`) `s` is interpolated through `trackLength` and wrapped.
 * @throws Error if the snapshots have different car counts.
 */
export function interpolateSnapshots(
  a: SimSnapshot,
  b: SimSnapshot,
  alpha: number,
  trackLength: number,
): SimSnapshot {
  if (a.cars.length !== b.cars.length) {
    throw new Error(`cannot interpolate ${a.cars.length} cars with ${b.cars.length} cars`);
  }
  const sEnd = b.lap > a.lap ? b.s + trackLength : b.s;
  let s = lerp(a.s, sEnd, alpha);
  if (s >= trackLength) {
    s -= trackLength;
  }
  const cars = a.cars.map((carA, i): CarPose => {
    const carB = b.cars[i];
    if (carB === undefined) {
      throw new Error(`missing car ${i}`);
    }
    return {
      pos: lerpVec(carA.pos, carB.pos, alpha),
      tangent: nlerp(carA.tangent, carB.tangent, alpha, carB.tangent),
      up: nlerp(carA.up, carB.up, alpha, carB.up),
    };
  });
  return {
    t: lerp(a.t, b.t, alpha),
    s,
    v: lerp(a.v, b.v, alpha),
    a: lerp(a.a, b.a, alpha),
    lap: b.lap,
    g: {
      vertical: lerp(a.g.vertical, b.g.vertical, alpha),
      lateral: lerp(a.g.lateral, b.g.lateral, alpha),
      longitudinal: lerp(a.g.longitudinal, b.g.longitudinal, alpha),
    },
    activeZoneMask: b.activeZoneMask,
    atRestInStation: b.atRestInStation,
    dispatched: b.dispatched,
    rideComplete: b.rideComplete,
    cars,
  };
}
