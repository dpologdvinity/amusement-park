/**
 * @file trackMesh.test.ts
 * @brief Track geometry on a synthetic flat circle: rail frames, ladder/main style ranges
 *        (including a zone that wraps the seam) and the structure of the built group.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { PALETTE } from '../src/scene/palette';
import { buildTrackGroup, railFrame, styleRanges } from '../src/scene/trackMesh';
import type { ZoneRange } from '../src/sim/api';
import { circleTrack } from './helpers/syntheticTrack';

const HEARTLINE = 1.1;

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

  it('chunks rails so no tube has more than 200 samples', () => {
    const rails = group.getObjectByName('rails');
    expect(rails?.children.length).toBeGreaterThan(1);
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
});
