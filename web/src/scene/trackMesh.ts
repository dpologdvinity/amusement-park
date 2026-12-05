/**
 * @file trackMesh.ts
 * @brief Three.js geometry for the track: rails, spine and diagonals, ties, the lift/station
 *        chain trough and the lift catwalk, all built from the baked heartline samples.
 *
 * Everything here is a pure function of the samples (no WebGL), so it runs and is tested in Node.
 * Frames are computed in sim coordinates and converted with `toThree` at the last moment.
 *
 * Layout of the rail plane at one sample: `center = H - heartline * up`; the rails sit at
 * `center +/- 0.55 * left` (left = up x tangent), the spine tube 0.85 m below the plane. Zones
 * that carry a chain or tires (Chain, Station, TireDrive) use a ladder style: ties and rails in
 * the lift colour plus a chain trough, with no spine or diagonals.
 */
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import type { TrackSamples, ZoneRange } from '../sim/api';
import type { Vec3 } from '../sim/snapshot';
import { toThree } from './coords';
import { PALETTE } from './palette';
import { segmentMatrix, unitCylinder } from './segment';

/** Rail centre offset from the rail-plane centre, along `left` (m). */
export const RAIL_HALF_GAUGE = 0.55;
/** Rail tube radius (m). */
export const RAIL_RADIUS = 0.075;
/** Spine tube centre below the rail plane (m). */
export const SPINE_OFFSET = 0.85;
/** Spine tube radius (m). */
export const SPINE_RADIUS = 0.2;
/** Diagonal strut radius (m). */
const DIAGONAL_RADIUS = 0.04;
/** Spacing of zig-zag diagonal nodes along s (m). */
const DIAGONAL_PITCH = 2.5;
/** Spacing of ties along s (m). */
const TIE_PITCH = 1.25;
/** Most samples in one rail/spine/trough chunk, so no single buffer is huge. */
export const MAX_CHUNK_SAMPLES = 200;
/** Radial segments of every tube. */
const TUBE_RADIAL_SEGMENTS = 8;

/** Chain trough half-width and depth (m). */
const TROUGH_HALF_WIDTH = 0.18;
const TROUGH_DEPTH = 0.14;
/** Catwalk: grate lateral extent (to the rider's right, so negative `left`), height, handrail. */
const CATWALK_INNER = -1.3;
const CATWALK_OUTER = -1.9;
const CATWALK_HEIGHT = -0.45;
const HANDRAIL_LATERAL = -1.95;
/** How far the Chain-zone catwalk reaches from the rail-plane centre, sideways (m). */
export const CATWALK_REACH = -HANDRAIL_LATERAL;
const HANDRAIL_HEIGHT = 0.55;
const HANDRAIL_RADIUS = 0.025;
const CATWALK_POST_PITCH = 2.5;

const TROUGH_COLOUR = 0x3a3a40;
const GRATE_COLOUR = 0x9a9a9a;

/** The rail-plane frame at one point of the track, in sim coordinates. */
export interface RailFrame {
  /** Rail-plane centre: heartline point minus `heartline * up`. */
  center: Vec3;
  /** Unit vector to the rider's left (`up x tangent`). */
  left: Vec3;
  up: Vec3;
  tangent: Vec3;
}

/** A stretch `[sBegin, sEnd)` of the track drawn in one style. */
export interface TrackStyleRange {
  sBegin: number;
  sEnd: number;
  style: 'main' | 'ladder';
}

/** Read the xyz triple at `index` of a packed array. */
function triple(array: Float64Array, index: number): Vec3 {
  return [array[3 * index] ?? 0, array[3 * index + 1] ?? 0, array[3 * index + 2] ?? 0];
}

/** Unit-length copy of `v`; the zero vector stays zero. */
function normalize(v: Vec3): Vec3 {
  const length = Math.hypot(v[0], v[1], v[2]);
  return length < 1e-12 ? [0, 0, 0] : [v[0] / length, v[1] / length, v[2] / length];
}

/** Cross product a x b. */
function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** Build a rail frame from a heartline point and its tangent and up. */
function frameFrom(pos: Vec3, tangent: Vec3, up: Vec3, heartline: number): RailFrame {
  const u = normalize(up);
  const t = normalize(tangent);
  return {
    center: [pos[0] - heartline * u[0], pos[1] - heartline * u[1], pos[2] - heartline * u[2]],
    left: normalize(cross(u, t)),
    up: u,
    tangent: t,
  };
}

/** The rail frame at sample `i` (wrapping), in sim coordinates. */
export function railFrame(samples: TrackSamples, i: number, heartline: number): RailFrame {
  const n = samples.s.length;
  const k = ((i % n) + n) % n;
  return frameFrom(
    triple(samples.pos, k),
    triple(samples.tangent, k),
    triple(samples.up, k),
    heartline,
  );
}

/** Index of the first sample with `s >= value` (`samples.s.length` if none). */
function lowerBound(s: Float64Array, value: number): number {
  let lo = 0;
  let hi = s.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if ((s[mid] ?? 0) < value) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}

/** Interpolate two vectors componentwise. */
function lerp3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

/**
 * The rail frame at arc length `s` (wrapped into one lap), linearly interpolated between the two
 * neighbouring samples; the gap from the last sample back to sample 0 spans the seam.
 */
export function frameAt(
  samples: TrackSamples,
  s: number,
  heartline: number,
  trackLength: number,
): RailFrame {
  const n = samples.s.length;
  const wrapped = ((s % trackLength) + trackLength) % trackLength;
  const i0 = Math.max(lowerBound(samples.s, wrapped + 1e-12) - 1, 0);
  const i1 = (i0 + 1) % n;
  const s0 = samples.s[i0] ?? 0;
  const s1 = i1 === 0 ? trackLength : (samples.s[i1] ?? trackLength);
  const t = s1 > s0 ? Math.min(Math.max((wrapped - s0) / (s1 - s0), 0), 1) : 0;
  return frameFrom(
    lerp3(triple(samples.pos, i0), triple(samples.pos, i1), t),
    lerp3(triple(samples.tangent, i0), triple(samples.tangent, i1), t),
    lerp3(triple(samples.up, i0), triple(samples.up, i1), t),
    heartline,
  );
}

/** Split a zone into one or two `[begin, end)` ranges inside one lap. */
function zoneIntervals(zone: ZoneRange, trackLength: number): [number, number][] {
  const out: [number, number][] =
    zone.sBegin <= zone.sEnd
      ? [[zone.sBegin, zone.sEnd]]
      : [
          [zone.sBegin, trackLength],
          [0, zone.sEnd],
        ];
  return out.filter(([begin, end]) => end > begin);
}

/**
 * Cover `[0, trackLength)` with consecutive style ranges. Chain, Station and TireDrive zones are
 * `ladder` (touching or overlapping ones merge); everything else, Brake included, is `main`. A zone
 * that wraps the seam yields a ladder range ending at `trackLength` and one starting at 0.
 */
export function styleRanges(zones: ZoneRange[], trackLength: number): TrackStyleRange[] {
  const ladder = zones
    .filter((zone) => zone.kind !== 'Brake')
    .flatMap((zone) => zoneIntervals(zone, trackLength))
    .sort((a, b) => a[0] - b[0]);
  const merged: [number, number][] = [];
  for (const [begin, end] of ladder) {
    const last = merged.at(-1);
    if (last !== undefined && begin <= last[1]) {
      last[1] = Math.max(last[1], end);
    } else {
      merged.push([begin, end]);
    }
  }
  const ranges: TrackStyleRange[] = [];
  let cursor = 0;
  for (const [begin, end] of merged) {
    if (begin > cursor) {
      ranges.push({ sBegin: cursor, sEnd: begin, style: 'main' });
    }
    ranges.push({ sBegin: begin, sEnd: end, style: 'ladder' });
    cursor = end;
  }
  if (cursor < trackLength) {
    ranges.push({ sBegin: cursor, sEnd: trackLength, style: 'main' });
  }
  return ranges;
}

/** The style at arc length `s` (wrapped). */
export function styleAt(
  ranges: TrackStyleRange[],
  s: number,
  trackLength: number,
): 'main' | 'ladder' {
  const wrapped = ((s % trackLength) + trackLength) % trackLength;
  return ranges.find((r) => wrapped >= r.sBegin && wrapped < r.sEnd)?.style ?? 'main';
}

/** A span of sample indices `lo..hi` inclusive; `hi` may equal the sample count (wraps to 0). */
interface IndexSpan {
  lo: number;
  hi: number;
}

/**
 * Sample-index span of `[sBegin, sEnd]`. Spans of consecutive ranges share their boundary index,
 * and a range ending at the track length ends at index `n` (= sample 0), so tubes close the seam.
 */
function indexSpan(
  samples: TrackSamples,
  sBegin: number,
  sEnd: number,
  trackLength: number,
): IndexSpan {
  const n = samples.s.length;
  const lo = lowerBound(samples.s, sBegin);
  const hi = sEnd >= trackLength ? n : lowerBound(samples.s, sEnd);
  return { lo, hi };
}

/** Chop a span into chunks of at most `MAX_CHUNK_SAMPLES` samples that share their end indices. */
function chunkSpan(span: IndexSpan): IndexSpan[] {
  const chunks: IndexSpan[] = [];
  const step = MAX_CHUNK_SAMPLES - 1;
  for (let lo = span.lo; lo < span.hi; lo += step) {
    chunks.push({ lo, hi: Math.min(lo + step, span.hi) });
  }
  return chunks;
}

/** A point at (`lateral` along left, `vertical` along up) from the rail-plane centre, in Three. */
function offsetPoint(frame: RailFrame, lateral: number, vertical: number): THREE.Vector3 {
  return toThree(
    frame.center[0] + lateral * frame.left[0] + vertical * frame.up[0],
    frame.center[1] + lateral * frame.left[1] + vertical * frame.up[1],
    frame.center[2] + lateral * frame.left[2] + vertical * frame.up[2],
  );
}

/** Rail-plane frames for the sample indices of a chunk. */
function chunkFrames(samples: TrackSamples, chunk: IndexSpan, heartline: number): RailFrame[] {
  const frames: RailFrame[] = [];
  for (let i = chunk.lo; i <= chunk.hi; i++) {
    frames.push(railFrame(samples, i, heartline));
  }
  return frames;
}

/** A tube through the points (consecutive duplicates removed), or undefined if too few remain. */
function tubeThrough(points: THREE.Vector3[], radius: number): THREE.BufferGeometry | undefined {
  const distinct = points.filter(
    (p, i) => i === 0 || p.distanceToSquared(points[i - 1] ?? p) > 1e-10,
  );
  if (distinct.length < 2) {
    return undefined;
  }
  const curve = new THREE.CatmullRomCurve3(distinct, false, 'centripetal');
  curve.arcLengthDivisions = Math.max(2 * distinct.length, 20);
  return new THREE.TubeGeometry(curve, distinct.length - 1, radius, TUBE_RADIAL_SEGMENTS, false);
}

/** A swept open profile (list of `[lateral, vertical]` points) along the frames of a chunk. */
function ribbonGeometry(
  frames: RailFrame[],
  profile: readonly (readonly [number, number])[],
): THREE.BufferGeometry {
  const width = profile.length;
  const positions = new Float32Array(3 * frames.length * width);
  const indices: number[] = [];
  frames.forEach((frame, row) => {
    profile.forEach(([lateral, vertical], column) => {
      offsetPoint(frame, lateral, vertical).toArray(positions, 3 * (row * width + column));
    });
    if (row > 0) {
      for (let column = 0; column + 1 < width; column++) {
        const a = (row - 1) * width + column;
        const b = row * width + column;
        indices.push(a, b, a + 1, a + 1, b, b + 1);
      }
    }
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

/** A standard material of the given sRGB hex colour. */
function material(hex: number, side: THREE.Side = THREE.FrontSide): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color().setHex(hex),
    roughness: 0.55,
    metalness: 0.05,
    side,
  });
}

/** A named mesh. */
function namedMesh(name: string, geometry: THREE.BufferGeometry, mat: THREE.Material): THREE.Mesh {
  const mesh = new THREE.Mesh(geometry, mat);
  mesh.name = name;
  return mesh;
}

/** Both rails of every chunk, one merged mesh per chunk, coloured by style. */
function buildRails(
  samples: TrackSamples,
  ranges: TrackStyleRange[],
  heartline: number,
  trackLength: number,
): THREE.Group {
  const group = new THREE.Group();
  group.name = 'rails';
  const mats = {
    main: material(PALETTE.rail),
    ladder: material(PALETTE.liftTrack),
  };
  for (const range of ranges) {
    for (const chunk of chunkSpan(indexSpan(samples, range.sBegin, range.sEnd, trackLength))) {
      const frames = chunkFrames(samples, chunk, heartline);
      const tubes = [RAIL_HALF_GAUGE, -RAIL_HALF_GAUGE]
        .map((lateral) =>
          tubeThrough(
            frames.map((frame) => offsetPoint(frame, lateral, 0)),
            RAIL_RADIUS,
          ),
        )
        .filter((tube): tube is THREE.BufferGeometry => tube !== undefined);
      const merged = tubes.length > 0 ? mergeGeometries(tubes) : null;
      tubes.forEach((tube) => {
        tube.dispose();
      });
      if (merged !== null) {
        const mesh = namedMesh('rail-chunk', merged, mats[range.style]);
        // Sample-index span (hi may be n = sample 0 over the seam), for tests and debugging.
        mesh.userData = { lo: chunk.lo, hi: chunk.hi };
        group.add(mesh);
      }
    }
  }
  return group;
}

/** The spine tube under main-style track only. */
function buildSpine(
  samples: TrackSamples,
  ranges: TrackStyleRange[],
  heartline: number,
  trackLength: number,
): THREE.Group {
  const group = new THREE.Group();
  group.name = 'spine';
  const mat = material(PALETTE.rail);
  for (const range of ranges.filter((r) => r.style === 'main')) {
    for (const chunk of chunkSpan(indexSpan(samples, range.sBegin, range.sEnd, trackLength))) {
      const tube = tubeThrough(
        chunkFrames(samples, chunk, heartline).map((frame) => offsetPoint(frame, 0, -SPINE_OFFSET)),
        SPINE_RADIUS,
      );
      if (tube !== undefined) {
        group.add(namedMesh('spine-chunk', tube, mat));
      }
    }
  }
  return group;
}

/** Ties every 1.25 m, one instanced mesh; maroon on ladder track, salmon on main. */
function buildTies(
  samples: TrackSamples,
  ranges: TrackStyleRange[],
  heartline: number,
  trackLength: number,
): THREE.InstancedMesh {
  const count = Math.floor((trackLength - 1e-9) / TIE_PITCH) + 1;
  const geometry = new THREE.BoxGeometry(2 * RAIL_HALF_GAUGE + 0.2, 0.08, 0.14);
  const mesh = new THREE.InstancedMesh(geometry, material(0xffffff), count);
  mesh.name = 'ties';
  const matrix = new THREE.Matrix4();
  const colours = {
    main: new THREE.Color().setHex(PALETTE.rail),
    ladder: new THREE.Color().setHex(PALETTE.liftTrack),
  };
  for (let k = 0; k < count; k++) {
    const s = k * TIE_PITCH;
    const frame = frameAt(samples, s, heartline, trackLength);
    matrix.makeBasis(toThree(...frame.left), toThree(...frame.up), toThree(...frame.tangent));
    matrix.setPosition(offsetPoint(frame, 0, -0.1));
    mesh.setMatrixAt(k, matrix);
    mesh.setColorAt(k, colours[styleAt(ranges, s, trackLength)]);
  }
  mesh.instanceMatrix.needsUpdate = true;
  if (mesh.instanceColor !== null) {
    mesh.instanceColor.needsUpdate = true;
  }
  return mesh;
}

/** Zig-zag diagonals between the rails and the spine, every 2.5 m of s, main style only. */
function buildDiagonals(
  samples: TrackSamples,
  ranges: TrackStyleRange[],
  heartline: number,
  trackLength: number,
): THREE.InstancedMesh {
  const matrices: THREE.Matrix4[] = [];
  const nodes = Math.floor(trackLength / DIAGONAL_PITCH);
  for (let k = 0; k < nodes; k++) {
    const s0 = k * DIAGONAL_PITCH;
    const sMid = s0 + DIAGONAL_PITCH / 2;
    const s1 = s0 + DIAGONAL_PITCH;
    if (
      styleAt(ranges, s0, trackLength) !== 'main' ||
      styleAt(ranges, sMid, trackLength) !== 'main' ||
      styleAt(ranges, s1 - 1e-6, trackLength) !== 'main'
    ) {
      continue;
    }
    const left = offsetPoint(frameAt(samples, s0, heartline, trackLength), RAIL_HALF_GAUGE, 0);
    const spine = offsetPoint(frameAt(samples, sMid, heartline, trackLength), 0, -SPINE_OFFSET);
    const right = offsetPoint(frameAt(samples, s1, heartline, trackLength), -RAIL_HALF_GAUGE, 0);
    matrices.push(
      segmentMatrix(left, spine, DIAGONAL_RADIUS),
      segmentMatrix(spine, right, DIAGONAL_RADIUS),
    );
  }
  const mesh = new THREE.InstancedMesh(unitCylinder(5), material(PALETTE.rail), matrices.length);
  mesh.name = 'diagonals';
  matrices.forEach((m, i) => {
    mesh.setMatrixAt(i, m);
  });
  mesh.instanceMatrix.needsUpdate = true;
  return mesh;
}

/** The chain trough: a shallow U channel between the rails along every ladder range. */
function buildTrough(
  samples: TrackSamples,
  ranges: TrackStyleRange[],
  heartline: number,
  trackLength: number,
): THREE.Group {
  const group = new THREE.Group();
  group.name = 'trough';
  const mat = material(TROUGH_COLOUR, THREE.DoubleSide);
  const profile = [
    [TROUGH_HALF_WIDTH, -0.06],
    [TROUGH_HALF_WIDTH, -TROUGH_DEPTH],
    [-TROUGH_HALF_WIDTH, -TROUGH_DEPTH],
    [-TROUGH_HALF_WIDTH, -0.06],
  ] as const;
  for (const range of ranges.filter((r) => r.style === 'ladder')) {
    for (const chunk of chunkSpan(indexSpan(samples, range.sBegin, range.sEnd, trackLength))) {
      group.add(
        namedMesh(
          'trough-chunk',
          ribbonGeometry(chunkFrames(samples, chunk, heartline), profile),
          mat,
        ),
      );
    }
  }
  return group;
}

/** Catwalk on the rider's right along every Chain zone: grate, two handrails, posts and struts. */
function buildCatwalk(
  samples: TrackSamples,
  zones: ZoneRange[],
  heartline: number,
  trackLength: number,
): THREE.Group {
  const group = new THREE.Group();
  group.name = 'catwalk';
  const grate = material(GRATE_COLOUR, THREE.DoubleSide);
  const rail = material(PALETTE.support);
  const postMatrices: THREE.Matrix4[] = [];
  const intervals = zones
    .filter((zone) => zone.kind === 'Chain')
    .flatMap((zone) => zoneIntervals(zone, trackLength));
  for (const [begin, end] of intervals) {
    for (const chunk of chunkSpan(indexSpan(samples, begin, end, trackLength))) {
      const frames = chunkFrames(samples, chunk, heartline);
      group.add(
        namedMesh(
          'grate-chunk',
          ribbonGeometry(frames, [
            [CATWALK_INNER, CATWALK_HEIGHT],
            [CATWALK_OUTER, CATWALK_HEIGHT],
          ]),
          grate,
        ),
      );
      for (const height of [HANDRAIL_HEIGHT, (HANDRAIL_HEIGHT + CATWALK_HEIGHT) / 2]) {
        const tube = tubeThrough(
          frames.map((frame) => offsetPoint(frame, HANDRAIL_LATERAL, height)),
          HANDRAIL_RADIUS,
        );
        if (tube !== undefined) {
          group.add(namedMesh('handrail-chunk', tube, rail));
        }
      }
    }
    const first = Math.ceil(begin / CATWALK_POST_PITCH);
    for (let k = first; k * CATWALK_POST_PITCH < end; k++) {
      const frame = frameAt(samples, k * CATWALK_POST_PITCH, heartline, trackLength);
      postMatrices.push(
        segmentMatrix(
          offsetPoint(frame, HANDRAIL_LATERAL, CATWALK_HEIGHT),
          offsetPoint(frame, HANDRAIL_LATERAL, HANDRAIL_HEIGHT),
          HANDRAIL_RADIUS,
        ),
        segmentMatrix(
          offsetPoint(frame, -RAIL_HALF_GAUGE, -0.1),
          offsetPoint(frame, CATWALK_INNER - 0.3, CATWALK_HEIGHT - 0.05),
          0.04,
        ),
      );
    }
  }
  const posts = new THREE.InstancedMesh(unitCylinder(5), rail, postMatrices.length);
  posts.name = 'catwalk-posts';
  postMatrices.forEach((m, i) => {
    posts.setMatrixAt(i, m);
  });
  posts.instanceMatrix.needsUpdate = true;
  if (postMatrices.length > 0) {
    group.add(posts);
  }
  return group;
}

/**
 * The whole track: `rails`, `spine`, `ties`, `diagonals`, `trough` and `catwalk` children of a
 * group named `track`. Rails, spine, trough and catwalk are chunked tubes/ribbons of at most 200
 * samples; ties, diagonals and posts are instanced, so the draw-call count stays modest.
 *
 * @param samples     baked heartline samples (sim coordinates)
 * @param zones       force zones; Chain/Station/TireDrive become ladder style, Chain gets a catwalk
 * @param heartline   rider heartline height above the rail plane (m), from the ABI
 * @param trackLength length of one lap (m); the samples close back onto sample 0 over the seam
 */
export function buildTrackGroup(
  samples: TrackSamples,
  zones: ZoneRange[],
  heartline: number,
  trackLength: number,
): THREE.Group {
  const ranges = styleRanges(zones, trackLength);
  const group = new THREE.Group();
  group.name = 'track';
  group.add(
    buildRails(samples, ranges, heartline, trackLength),
    buildSpine(samples, ranges, heartline, trackLength),
    buildTies(samples, ranges, heartline, trackLength),
    buildDiagonals(samples, ranges, heartline, trackLength),
    buildTrough(samples, ranges, heartline, trackLength),
    buildCatwalk(samples, zones, heartline, trackLength),
  );
  return group;
}
