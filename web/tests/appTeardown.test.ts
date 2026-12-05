/**
 * @file appTeardown.test.ts
 * @brief App failure paths with a fake renderer (jsdom has no GL): a construction failure and a
 *        frame failure both clean up fully, keep the ORIGINAL error, and still reach `onError`
 *        even when a cleanup itself throws.
 * @vitest-environment jsdom
 */
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { App } from '../src/app';

/** Knobs and probes shared with the hoisted mock factories. */
const state = vi.hoisted(() => ({
  fisheyeError: null as Error | null,
  poseError: null as Error | null,
  supportsError: null as Error | null,
  rendererDisposeError: null as Error | null,
  contextLosses: 0,
  trackGeometryDisposed: 0,
}));

vi.mock('three', async (importOriginal) => {
  const actual = await importOriginal<typeof import('three')>();
  /** Just enough of WebGLRenderer for EffectComposer and App; jsdom cannot create a context. */
  class FakeRenderer {
    setPixelRatio(): void {}
    getPixelRatio(): number {
      return 1;
    }
    setSize(): void {}
    getSize(target: InstanceType<typeof actual.Vector2>): InstanceType<typeof actual.Vector2> {
      return target.set(1, 1);
    }
    forceContextLoss(): void {
      state.contextLosses++;
    }
    dispose(): void {
      if (state.rendererDisposeError !== null) throw state.rendererDisposeError;
    }
  }
  return { ...actual, WebGLRenderer: FakeRenderer };
});

vi.mock('../src/camera/fisheye', async (importOriginal) => {
  const actual = await importOriginal<typeof import('../src/camera/fisheye')>();
  return {
    ...actual,
    createFisheyePass: (k: number, aspect?: number) => {
      if (state.fisheyeError !== null) throw state.fisheyeError;
      return actual.createFisheyePass(k, aspect);
    },
  };
});

vi.mock('../src/scene/trackMesh', async () => {
  const THREE = await vi.importActual<typeof import('three')>('three');
  return {
    styleRanges: () => [],
    buildTrackGroup: () => {
      const geometry = new THREE.BoxGeometry(1, 1, 1);
      geometry.addEventListener('dispose', () => {
        state.trackGeometryDisposed++;
      });
      const group = new THREE.Group();
      group.add(new THREE.Mesh(geometry, new THREE.MeshBasicMaterial()));
      return group;
    },
  };
});

vi.mock('../src/scene/supports', async () => {
  const THREE = await vi.importActual<typeof import('three')>('three');
  return {
    planSupports: () => [],
    buildSupportGroup: () => {
      if (state.supportsError !== null) throw state.supportsError;
      return new THREE.Group();
    },
  };
});

vi.mock('../src/scene/train', async () => {
  const THREE = await vi.importActual<typeof import('three')>('three');
  return {
    buildTrain: () => new THREE.Group(),
    poseTrain: () => {
      if (state.poseError !== null) throw state.poseError;
    },
  };
});

const CAR = { pos: [0, 0, 1], tangent: [1, 0, 0], up: [0, 0, 1] } as const;
const SNAPSHOT = {
  t: 0,
  s: 0,
  v: 0,
  a: 0,
  lap: 0,
  g: { vertical: 1, lateral: 0, longitudinal: 0 },
  activeZoneMask: 0,
  atRestInStation: true,
  dispatched: false,
  rideComplete: false,
  cars: [CAR],
};

vi.mock('../src/sim/api', () => ({
  fetchTrack: () => Promise.resolve(new ArrayBuffer(0)),
  CoasterSim: {
    load: () =>
      Promise.resolve({
        reset: () => undefined,
        step: () => undefined,
        snapshot: () => SNAPSHOT,
        dispatch: () => false,
        trackLength: 100,
        heartlineHeight: 1.1,
        zones: [],
        trackSamples: {
          s: new Float64Array([0, 1]),
          pos: new Float64Array([0, 0, 0, 1, 1, 0]),
          tangent: new Float64Array(6),
          up: new Float64Array(6),
        },
      }),
  },
}));

let frames: ((nowMs: number) => void)[] = [];

beforeEach(() => {
  state.fisheyeError = null;
  state.poseError = null;
  state.supportsError = null;
  state.rendererDisposeError = null;
  state.contextLosses = 0;
  state.trackGeometryDisposed = 0;
  frames = [];
  vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockImplementation(((id: string) =>
    id === 'webgl2' ? { getExtension: () => null } : null) as HTMLCanvasElement['getContext']);
  vi.stubGlobal('requestAnimationFrame', (cb: (nowMs: number) => void) => frames.push(cb));
  vi.stubGlobal('cancelAnimationFrame', () => undefined);
});

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe('App construction failure', () => {
  it('rethrows the original error (not a TypeError) and removes the canvas when the fisheye pass fails', async () => {
    const boom = new Error('fisheye boom');
    state.fisheyeError = boom;
    const root = document.createElement('div');
    await expect(App.start(root, vi.fn())).rejects.toBe(boom);
    expect(root.childElementCount).toBe(0);
    expect(state.contextLosses).toBe(1);
  });

  it('disposes the groups already built when a later group throws', async () => {
    const boom = new Error('supports boom');
    state.supportsError = boom;
    const root = document.createElement('div');
    await expect(App.start(root, vi.fn())).rejects.toBe(boom);
    expect(state.trackGeometryDisposed).toBe(1);
    expect(root.childElementCount).toBe(0);
  });
});

describe('App frame failure', () => {
  it('reports the frame error and cleans up even when a cleanup throws', async () => {
    const consoleError = vi.spyOn(console, 'error').mockImplementation(() => undefined);
    const onError = vi.fn();
    const root = document.createElement('div');
    await App.start(root, onError);
    expect(root.querySelector('canvas#ride-canvas')).not.toBeNull();

    const frameError = new Error('frame boom');
    state.poseError = frameError;
    state.rendererDisposeError = new Error('cleanup boom');
    const first = frames.shift();
    expect(first).toBeDefined();
    first?.(16);

    expect(onError).toHaveBeenCalledExactlyOnceWith(frameError);
    expect(String(consoleError.mock.calls.flat())).toContain('cleanup boom');
    // The other cleanups still ran: no canvas, no HUD, and no further frame was scheduled.
    expect(root.childElementCount).toBe(0);
    expect(frames).toHaveLength(0);
  });
});
