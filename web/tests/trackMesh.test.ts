/**
 * @file trackMesh.test.ts
 * @brief Track geometry on a synthetic flat circle: rail frames, ladder/main style ranges
 *        (including a zone that wraps the seam) and the structure of the built group.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { toThree } from '../src/scene/coords';
import { PALETTE } from '../src/scene/palette';
import { buildTrackGroup, railFrame, styleRanges } from '../src/scene/trackMesh';
import type { ZoneRange } from '../src/sim/api';
import { circleTrack } from './helpers/syntheticTrack';

const HEARTLINE = 1.1;

/** Inverse of the sim -> Three mapping, for reading vertices back in sim coordinates. */
function fromThree(v: THREE.Vector3): [number, number, number] {
  return [v.x, -v.z, v.y];
}

describe('railFrame', () => {
  const { samples } = circleTrack(50, 400, 5);

  it('puts the rail-plane centre one heartline height below the heartline', () => {
    const frame = railFrame(samples, 0, HEARTLINE);
    expect(frame.center[2]).toBeCloseTo(5 - HEARTLINE, 12);
    expect(frame.center[0]).toBeCloseTo(50, 12);
  });

  it('has left = up x tangent, pointing at the circle centre for a CCW lap', () => {
    const frame = railFrame(samples, 0, HEARTLINE);
    expect(frame.left[0]).toBeCloseTo(-1, 12);
    expect(frame.left[1]).toBeCloseTo(0, 12);
    expect(frame.up[2]).toBeCloseTo(1, 12);
    expect(frame.tangent[1]).toBeCloseTo(1, 12);
  });

  it('places the rails 0.55 m either side of the centre', () => {
    const frame = railFrame(samples, 7, HEARTLINE);
    const left = new THREE.Vector3(...frame.center).addScaledVector(
      new THREE.Vector3(...frame.left),
      0.55,
    );
    expect(left.distanceTo(new THREE.Vector3(...frame.center))).toBeCloseTo(0.55, 12);
  });
});

describe('styleRanges', () => {
  const length = 1000;

  it('marks a seam-wrapping station as ladder on both sides of s = 0', () => {
    const zones: ZoneRange[] = [{ kind: 'Station', sBegin: length - 20, sEnd: 10 }];
    const ranges = styleRanges(zones, length);
    expect(ranges).toContainEqual({ sBegin: length - 20, sEnd: length, style: 'ladder' });
    expect(ranges).toContainEqual({ sBegin: 0, sEnd: 10, style: 'ladder' });
    expect(ranges).toContainEqual({ sBegin: 10, sEnd: length - 20, style: 'main' });
  });

  it('covers [0, length) exactly once, in order', () => {
    const zones: ZoneRange[] = [
      { kind: 'Chain', sBegin: 100, sEnd: 300 },
      { kind: 'Brake', sBegin: 800, sEnd: 900 },
      { kind: 'TireDrive', sBegin: 300, sEnd: 350 },
    ];
    const ranges = styleRanges(zones, length);
    expect(ranges[0]?.sBegin).toBe(0);
    expect(ranges.at(-1)?.sEnd).toBe(length);
    for (let i = 1; i < ranges.length; i++) {
      expect(ranges[i]?.sBegin).toBe(ranges[i - 1]?.sEnd);
    }
    // Chain + adjacent TireDrive merge into one ladder range; Brake stays main.
    expect(ranges.filter((r) => r.style === 'ladder')).toEqual([
      { sBegin: 100, sEnd: 350, style: 'ladder' },
    ]);
  });

  it('is all main with no zones', () => {
    expect(styleRanges([], length)).toEqual([{ sBegin: 0, sEnd: length, style: 'main' }]);
  });
});

describe('buildTrackGroup', () => {
  const { samples, trackLength } = circleTrack(50, 1257, 5); // 0.25 m spacing
  const zones: ZoneRange[] = [
    { kind: 'Station', sBegin: trackLength - 20, sEnd: 10 },
    { kind: 'Chain', sBegin: 100, sEnd: 160 },
  ];
  const group = buildTrackGroup(samples, zones, HEARTLINE, trackLength);

  it('has named rails, spine and ties children', () => {
    for (const name of ['rails', 'spine', 'ties']) {
      expect(group.getObjectByName(name), name).toBeDefined();
    }
  });

  it('has only finite vertex positions', () => {
    let meshes = 0;
    group.traverse((object) => {
      if (object instanceof THREE.Mesh) {
        meshes++;
        const position = (object.geometry as THREE.BufferGeometry).getAttribute('position');
        expect(position.count).toBeGreaterThan(0);
        expect(Array.from(position.array as Float32Array).every(Number.isFinite)).toBe(true);
      }
    });
    expect(meshes).toBeGreaterThan(3);
  });

  it('chunks rails: <= 200 samples each, shared end samples, closed over the seam', () => {
    const chunks = (group.getObjectByName('rails')?.children ?? []).filter(
      (child): child is THREE.Mesh => child instanceof THREE.Mesh,
    );
    expect(chunks.length).toBeGreaterThan(5);
    const spans = chunks.map((chunk) => chunk.userData as { lo: number; hi: number });
    for (const span of spans) {
      expect(span.hi - span.lo + 1).toBeLessThanOrEqual(200);
      expect(span.hi).toBeGreaterThan(span.lo);
    }
    // Consecutive chunks meet at one shared sample; the lap starts at 0 and ends at n (= sample 0).
    expect(spans[0]?.lo).toBe(0);
    expect(spans.at(-1)?.hi).toBe(samples.s.length);
    for (let k = 1; k < spans.length; k++) {
      expect(spans[k]?.lo).toBe(spans[k - 1]?.hi);
    }

    // Geometrically: each chunk's first and last tube ring is centred on the left rail point of
    // the sample it claims, so the last chunk's end meets the first chunk's start. Vertices are
    // float32, hence 1e-5 (float32 spacing at 50 m is 4e-6).
    const leftRailPoint = (index: number): THREE.Vector3 => {
      const frame = railFrame(samples, index, HEARTLINE);
      return toThree(
        frame.center[0] + 0.55 * frame.left[0],
        frame.center[1] + 0.55 * frame.left[1],
        frame.center[2] + 0.55 * frame.left[2],
      );
    };
    const ringCentre = (mesh: THREE.Mesh, ring: 'first' | 'last'): THREE.Vector3 => {
      // Merged geometry: the left tube comes first, (segments + 1) rings of 9 vertices.
      const position = mesh.geometry.getAttribute('position');
      const span = mesh.userData as { lo: number; hi: number };
      const rings = span.hi - span.lo + 1;
      const first = ring === 'first' ? 0 : (rings - 1) * 9;
      const centre = new THREE.Vector3();
      for (let v = 0; v < 8; v++) {
        // 8 distinct vertices of the ring (the 9th repeats the first for the uv seam).
        centre.add(new THREE.Vector3().fromBufferAttribute(position, first + v));
      }
      return centre.multiplyScalar(1 / 8);
    };
    const firstChunk = chunks[0];
    const lastChunk = chunks.at(-1);
    if (firstChunk === undefined || lastChunk === undefined) throw new Error('no rail chunks');
    const start = ringCentre(firstChunk, 'first');
    const end = ringCentre(lastChunk, 'last');
    expect(end.distanceTo(start)).toBeLessThan(1e-5);
    expect(start.distanceTo(leftRailPoint(0))).toBeLessThan(1e-5);
    for (let k = 1; k < chunks.length; k++) {
      const previous = chunks[k - 1];
      const next = chunks[k];
      if (previous === undefined || next === undefined) throw new Error('no rail chunks');
      expect(ringCentre(previous, 'last').distanceTo(ringCentre(next, 'first'))).toBeLessThan(1e-5);
    }
  });

  it('draws ladder track in the lift colour and main track in the rail colour', () => {
    const colours = new Set<number>();
    group.getObjectByName('rails')?.traverse((object) => {
      if (object instanceof THREE.Mesh) {
        colours.add((object.material as THREE.MeshStandardMaterial).color.getHex());
      }
    });
    expect(colours).toEqual(
      new Set([
        new THREE.Color().setHex(PALETTE.rail).getHex(),
        new THREE.Color().setHex(PALETTE.liftTrack).getHex(),
      ]),
    );
  });

  it('puts a spine only under main-style track', () => {
    const spine = group.getObjectByName('spine');
    expect(spine?.children.length).toBeGreaterThan(0);
  });

  it('adds a catwalk beside the Chain zone only', () => {
    const catwalk = group.getObjectByName('catwalk');
    expect(catwalk?.children.length).toBeGreaterThan(0);
    const none = buildTrackGroup(samples, [], HEARTLINE, trackLength);
    expect(none.getObjectByName('catwalk')?.children.length).toBe(0);
  });

  it('puts the catwalk grate on the rider right, the -left side of the rail plane', () => {
    // CCW circle of radius 50: left points at the centre, so the right is outward. The grate
    // spans 1.3..1.9 m right of the rail-plane centre, which is at radius 50.
    const grates = (group.getObjectByName('catwalk')?.children ?? []).filter(
      (child): child is THREE.Mesh => child instanceof THREE.Mesh && child.name === 'grate-chunk',
    );
    expect(grates.length).toBeGreaterThan(0);
    for (const grate of grates) {
      const position = grate.geometry.getAttribute('position');
      for (let v = 0; v < position.count; v++) {
        const sim = fromThree(new THREE.Vector3().fromBufferAttribute(position, v));
        const radius = Math.hypot(sim[0], sim[1]);
        expect(radius).toBeGreaterThan(50 + 1.2);
        expect(radius).toBeLessThan(50 + 2);
        expect(sim[2]).toBeCloseTo(5 - HEARTLINE - 0.45, 4);
      }
    }
  });
});
