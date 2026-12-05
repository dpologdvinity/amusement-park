/**
 * @file scene.real.test.ts
 * @brief Performance sanity for the scene builders on the real Ride of Steel samples: the track
 *        and support groups must build quickly in Node, stay under a vertex budget, and keep the
 *        draw-call count modest. Needs `npm run build:wasm` and `npm run build:track` first.
 */
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { GROUND_Z } from '../src/scene/environment';
import { buildSupportGroup, planSupports } from '../src/scene/supports';
import { buildTrackGroup, styleRanges } from '../src/scene/trackMesh';
import { CoasterSim } from '../src/sim/api';

const MAX_VERTICES = 3_000_000;
const MAX_BUILD_SECONDS = 20;
const MAX_DRAW_CALLS = 400;

/** Read a build output, naming the npm script that creates it if it is missing. */
function readBuilt(url: URL, script: string): Buffer {
  try {
    return readFileSync(url);
  } catch {
    throw new Error(`${url.pathname} is missing: run \`npm run ${script}\` first`);
  }
}

/** Vertices drawn by a group: instanced meshes count once per instance. */
function countVertices(root: THREE.Object3D): { vertices: number; drawCalls: number } {
  let vertices = 0;
  let drawCalls = 0;
  root.traverse((object) => {
    if (object instanceof THREE.Mesh) {
      const geometry = object.geometry as THREE.BufferGeometry;
      const perInstance = geometry.getAttribute('position').count;
      vertices += perInstance * (object instanceof THREE.InstancedMesh ? object.count : 1);
      drawCalls++;
    }
  });
  return { vertices, drawCalls };
}

describe('scene on the real track', () => {
  it('builds the track and supports within budget', async () => {
    const trk = new Uint8Array(
      readBuilt(new URL('../public/ride-of-steel.trk', import.meta.url), 'build:track'),
    ).buffer;
    const wasm = new Uint8Array(
      readBuilt(new URL('../src/wasm/generated/coaster.wasm', import.meta.url), 'build:wasm'),
    );
    const sim = await CoasterSim.load(trk, { wasmBinary: wasm });

    const started = performance.now();
    const track = buildTrackGroup(
      sim.trackSamples,
      sim.zones,
      sim.heartlineHeight,
      sim.trackLength,
    );
    const trackMs = performance.now() - started;
    const specs = planSupports(
      sim.trackSamples,
      sim.heartlineHeight,
      GROUND_Z,
      sim.trackLength,
      styleRanges(sim.zones, sim.trackLength),
      sim.zones,
    );
    const supports = buildSupportGroup(specs);
    const totalMs = performance.now() - started;

    const trackCounts = countVertices(track);
    const supportCounts = countVertices(supports);
    const vertices = trackCounts.vertices + supportCounts.vertices;
    const drawCalls = trackCounts.drawCalls + supportCounts.drawCalls;
    console.info(
      `scene build: track ${trackMs.toFixed(0)} ms, total ${totalMs.toFixed(0)} ms; ` +
        `${sim.trackSamples.s.length} samples, ${specs.length} supports; ` +
        `vertices: track ${trackCounts.vertices}, supports ${supportCounts.vertices}; ` +
        `draw calls ${drawCalls}`,
    );

    expect(specs.length).toBeGreaterThan(50);
    expect(vertices).toBeLessThan(MAX_VERTICES);
    expect(totalMs / 1000).toBeLessThan(MAX_BUILD_SECONDS);
    expect(drawCalls).toBeLessThan(MAX_DRAW_CALLS);
  });
});
