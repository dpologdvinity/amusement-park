/**
 * @file supports.ts
 * @brief Support columns under the track: where to put them (`planSupports`, pure maths on the
 *        baked samples) and the instanced Three.js meshes that draw them (`buildSupportGroup`).
 *
 * A column hangs from the spine bottom of every sample at a multiple of 10 m of s and runs
 * straight down. Where another stretch of track passes below it (the helix self-crossings and the
 * lift), the column is shortened so that its base stops 1.2 m above that track's heartline (clear
 * of the lower train's envelope), or dropped if what is left is under 1 m, rather than being drawn
 * through the rails and the riders. "Below" means close enough in plan that the column's own
 * footprint touches the lower train's envelope: the column's footprint radius plus the lower
 * envelope's half-width plus a margin. Under ladder-style track (lift, station) there is no spine, so
 * the column reaches up to tie level, 0.15 m below the rail plane.
 */
import * as THREE from 'three';
import type { TrackSamples, ZoneRange } from '../sim/api';
import type { Vec3 } from '../sim/snapshot';
import { toThree } from './coords';
import { PALETTE } from './palette';
import { segmentMatrix, unitCylinder } from './segment';
import {
  CATWALK_REACH,
  SPINE_OFFSET,
  SPINE_RADIUS,
  railFrame,
  styleAt,
  styleRanges,
  type TrackStyleRange,
} from './trackMesh';

/** A column from `top` (the spine bottom) straight down to `base`, in sim coordinates. */
export interface SupportSpec {
  base: Vec3;
  top: Vec3;
  /** `lattice` for tall towers (over 25 m), `column` otherwise. */
  kind: 'column' | 'lattice';
  /** True for short concrete piers (under 8 m). */
  pier: boolean;
}

/** Distance between supports along s (m). */
export const SUPPORT_PITCH = 10;
/** The spine bottom must be more than this above the ground for a column to exist (m). */
const MIN_CLEARANCE = 1.5;
/** Rail plane to tie level: where a column ends under ladder-style track, which has no spine (m). */
const TIE_DROP = 0.15;
/** A column's base stays this far above the heartline of lower track (m); clears the train. */
const TRACK_CLEARANCE = 1.2;
/** Extra plan distance kept beyond the footprint and the lower envelope (m). */
const CLEARANCE_MARGIN = 0.3;
/** Half-width of a train (m): what lower track occupies sideways, away from a Chain catwalk. */
const TRAIN_HALF_WIDTH = 0.8;
/** Track that is closer than this in s is the column's own track, not a crossing (m). */
const SAME_TRACK_S = 8;
/** Shortened columns under this length are dropped (m). */
const MIN_COLUMN_LENGTH = 1;
/** Taller than this is a lattice tower (m). */
const LATTICE_MIN_HEIGHT = 25;
/** Shorter than this is a concrete pier (m). */
const PIER_MAX_HEIGHT = 8;
/** Spatial-hash cell size (m). */
const GRID_CELL = 2;

/** Radii and lattice proportions (m). */
const COLUMN_RADIUS = 0.3;
const PIER_RADIUS = 0.5;
const LATTICE_HALF_WIDTH = 0.7;
const LATTICE_LEG_RADIUS = 0.1;
const LATTICE_BRACE_RADIUS = 0.045;
const LATTICE_PANEL_HEIGHT = 3;

/** Plan-view reach of a lattice tower from its axis: the leg at a corner, plus the leg tube (m). */
const LATTICE_FOOTPRINT = Math.hypot(LATTICE_HALF_WIDTH, LATTICE_HALF_WIDTH) + LATTICE_LEG_RADIUS;
/**
 * Footprint radius used while searching for lower track, before the final height (and hence the
 * support kind) is known: lattice if the unshortened column is a tower, else the widest of the
 * column and pier tubes. Being conservative can only make a shortened column stop a little higher.
 */
function footprintRadius(fullHeight: number): number {
  return fullHeight > LATTICE_MIN_HEIGHT ? LATTICE_FOOTPRINT : Math.max(COLUMN_RADIUS, PIER_RADIUS);
}
/** Largest plan distance at which lower track can matter: widest footprint + envelope + margin. */
const MAX_NEAR_RADIUS = LATTICE_FOOTPRINT + CATWALK_REACH + CLEARANCE_MARGIN;
/** Grid cells to search around a column's cell so every neighbour within `MAX_NEAR_RADIUS` is seen. */
const GRID_RANGE = Math.ceil(MAX_NEAR_RADIUS / GRID_CELL);

/** Hash key of the grid cell containing plan position (x, y). */
function cellKey(cx: number, cy: number): string {
  return `${cx},${cy}`;
}

/** Plan-view (x, y) 2 m grid over all samples: cell -> sample indices. */
function buildGrid(samples: TrackSamples): Map<string, number[]> {
  const grid = new Map<string, number[]>();
  for (let i = 0; i < samples.s.length; i++) {
    const key = cellKey(
      Math.floor((samples.pos[3 * i] ?? 0) / GRID_CELL),
      Math.floor((samples.pos[3 * i + 1] ?? 0) / GRID_CELL),
    );
    const cell = grid.get(key);
    if (cell === undefined) {
      grid.set(key, [i]);
    } else {
      cell.push(i);
    }
  }
  return grid;
}

/**
 * Where to put support columns.
 *
 * @param samples     baked heartline samples (sim coordinates)
 * @param heartline   rider heartline height above the rail plane (m)
 * @param groundZ     sim height of the ground (m)
 * @param trackLength length of one lap (m); the samples wrap back onto sample 0 over the seam
 * @param styles      style ranges covering the lap (`styleRanges`); a `ladder` support has no
 *                    spine, so its column reaches tie level instead of the spine bottom
 * @param zones       force zones; lower track in a Chain zone has a catwalk, which widens the
 *                    envelope a column must keep clear of (omit for none)
 * @returns one spec per support, in track order
 */
export function planSupports(
  samples: TrackSamples,
  heartline: number,
  groundZ: number,
  trackLength: number,
  styles: TrackStyleRange[],
  zones: readonly ZoneRange[] = [],
): SupportSpec[] {
  const n = samples.s.length;
  if (n < 2) {
    return [];
  }
  const grid = buildGrid(samples);
  // Chain zones as `ladder` ranges (styleRanges splits a zone that wraps the seam in two and
  // styleAt tests them half-open, like the sim), so catwalk membership of a sample is one lookup.
  const catwalks = styleRanges(
    zones.filter((zone) => zone.kind === 'Chain'),
    trackLength,
  );
  const specs: SupportSpec[] = [];

  for (let i = 0; i < n; i++) {
    const s = samples.s[i] ?? 0;
    const previous = i === 0 ? -1 : (samples.s[i - 1] ?? 0);
    if (i > 0 && Math.floor(s / SUPPORT_PITCH) === Math.floor(previous / SUPPORT_PITCH)) {
      continue; // not the first sample of this 10 m bin
    }
    const frame = railFrame(samples, i, heartline);
    const drop =
      styleAt(styles, s, trackLength) === 'ladder' ? TIE_DROP : SPINE_OFFSET + SPINE_RADIUS;
    const top: Vec3 = [
      frame.center[0] - drop * frame.up[0],
      frame.center[1] - drop * frame.up[1],
      frame.center[2] - drop * frame.up[2],
    ];
    if (top[2] - groundZ <= MIN_CLEARANCE) {
      continue;
    }

    // Lift the base above any other stretch of track passing underneath.
    let baseZ = groundZ;
    const cx = Math.floor(top[0] / GRID_CELL);
    const cy = Math.floor(top[1] / GRID_CELL);
    const footprint = footprintRadius(top[2] - groundZ);
    for (let dx = -GRID_RANGE; dx <= GRID_RANGE; dx++) {
      for (let dy = -GRID_RANGE; dy <= GRID_RANGE; dy++) {
        for (const j of grid.get(cellKey(cx + dx, cy + dy)) ?? []) {
          const ds = Math.abs((samples.s[j] ?? 0) - s);
          if (Math.min(ds, trackLength - ds) <= SAME_TRACK_S) {
            continue;
          }
          const sj = samples.s[j] ?? 0;
          const envelope =
            styleAt(catwalks, sj, trackLength) === 'ladder' ? CATWALK_REACH : TRAIN_HALF_WIDTH;
          const z = samples.pos[3 * j + 2] ?? 0;
          const distance = Math.hypot(
            (samples.pos[3 * j] ?? 0) - top[0],
            (samples.pos[3 * j + 1] ?? 0) - top[1],
          );
          if (distance < footprint + envelope + CLEARANCE_MARGIN && z < top[2]) {
            baseZ = Math.max(baseZ, z + TRACK_CLEARANCE);
          }
        }
      }
    }

    const height = top[2] - baseZ;
    if (height < MIN_COLUMN_LENGTH) {
      continue;
    }
    specs.push({
      base: [top[0], top[1], baseZ],
      top,
      kind: height > LATTICE_MIN_HEIGHT ? 'lattice' : 'column',
      pier: height < PIER_MAX_HEIGHT,
    });
  }
  return specs;
}

/** Append the instances of one lattice tower (4 legs, ring braces, face diagonals) to `out`. */
function latticeInstances(spec: SupportSpec, out: THREE.Matrix4[]): void {
  const height = spec.top[2] - spec.base[2];
  const panels = Math.max(1, Math.round(height / LATTICE_PANEL_HEIGHT));
  const corners: readonly (readonly [number, number])[] = [
    [-LATTICE_HALF_WIDTH, -LATTICE_HALF_WIDTH],
    [LATTICE_HALF_WIDTH, -LATTICE_HALF_WIDTH],
    [LATTICE_HALF_WIDTH, LATTICE_HALF_WIDTH],
    [-LATTICE_HALF_WIDTH, LATTICE_HALF_WIDTH],
  ];
  const point = (corner: number, level: number): THREE.Vector3 => {
    const [ox, oy] = corners[corner] ?? [0, 0];
    return toThree(spec.base[0] + ox, spec.base[1] + oy, spec.base[2] + (height * level) / panels);
  };
  for (let c = 0; c < 4; c++) {
    out.push(segmentMatrix(point(c, 0), point(c, panels), LATTICE_LEG_RADIUS));
  }
  for (let level = 0; level <= panels; level++) {
    for (let c = 0; c < 4; c++) {
      out.push(segmentMatrix(point(c, level), point((c + 1) % 4, level), LATTICE_BRACE_RADIUS));
    }
  }
  for (let level = 0; level < panels; level++) {
    for (let c = 0; c < 4; c++) {
      const next = (c + 1) % 4;
      const flip = (level + c) % 2 === 0;
      out.push(
        segmentMatrix(
          point(flip ? c : next, level),
          point(flip ? next : c, level + 1),
          LATTICE_BRACE_RADIUS,
        ),
      );
    }
  }
}

/** One instanced unit-cylinder mesh from a list of matrices (none if the list is empty). */
function instanced(name: string, hex: number, matrices: THREE.Matrix4[]): THREE.InstancedMesh {
  const mesh = new THREE.InstancedMesh(
    unitCylinder(8),
    new THREE.MeshStandardMaterial({
      color: new THREE.Color().setHex(hex),
      roughness: 0.6,
      metalness: 0.1,
    }),
    matrices.length,
  );
  mesh.name = name;
  matrices.forEach((matrix, i) => {
    mesh.setMatrixAt(i, matrix);
  });
  mesh.instanceMatrix.needsUpdate = true;
  return mesh;
}

/**
 * Draw the supports: `steel` (light-blue columns and lattice towers) and `piers` (concrete), each
 * one instanced mesh, in a group named `supports`. Empty specs give an empty group.
 */
export function buildSupportGroup(specs: SupportSpec[]): THREE.Group {
  const group = new THREE.Group();
  group.name = 'supports';
  const steel: THREE.Matrix4[] = [];
  const piers: THREE.Matrix4[] = [];
  for (const spec of specs) {
    if (spec.kind === 'lattice') {
      latticeInstances(spec, steel);
    } else {
      const matrix = segmentMatrix(
        toThree(...spec.base),
        toThree(...spec.top),
        spec.pier ? PIER_RADIUS : COLUMN_RADIUS,
      );
      (spec.pier ? piers : steel).push(matrix);
    }
  }
  if (steel.length > 0) {
    group.add(instanced('steel', PALETTE.support, steel));
  }
  if (piers.length > 0) {
    group.add(instanced('piers', PALETTE.pier, piers));
  }
  return group;
}
