/**
 * @file app.test.ts
 * @brief App.start fails with a readable message when WebGL is missing (Review Focus 2), before
 *        it downloads anything. Runs under jsdom, which has no WebGL.
 * @vitest-environment jsdom
 */
import { afterEach, describe, expect, it, vi } from 'vitest';
import { App } from '../src/app';

vi.mock('../src/sim/api', () => ({
  fetchTrack: vi.fn(() => Promise.resolve(new ArrayBuffer(0))),
  CoasterSim: { load: vi.fn(() => Promise.resolve({ reset: vi.fn() })) },
}));

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe('App.start', () => {
  it('probes WebGL 2 only and rejects with a readable message when it is missing', async () => {
    const asked: string[] = [];
    vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockImplementation(((id: string) => {
      asked.push(id);
      return null;
    }) as HTMLCanvasElement['getContext']);

    const root = document.createElement('div');
    await expect(App.start(root, vi.fn())).rejects.toThrow('WebGL is not available');
    await expect(App.start(root, vi.fn())).rejects.toThrow('WebGL 2');
    expect(new Set(asked)).toEqual(new Set(['webgl2']));
    expect(root.childElementCount).toBe(0);
  });

  it('removes the canvas again when construction fails after it was appended', async () => {
    // The probe succeeds, but the renderer cannot really use the fake context and throws.
    vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockImplementation(((id: string) =>
      id === 'webgl2' ? { getExtension: () => null } : null) as HTMLCanvasElement['getContext']);

    const root = document.createElement('div');
    await expect(App.start(root, vi.fn())).rejects.toThrow();
    expect(root.querySelector('canvas')).toBeNull();
    expect(root.childElementCount).toBe(0);
  });
});
