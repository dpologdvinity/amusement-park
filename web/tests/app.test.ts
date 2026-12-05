/**
 * @file app.test.ts
 * @brief App.start fails with a readable message when WebGL is missing (Review Focus 2), before
 *        it downloads anything. Runs under jsdom, which has no WebGL.
 * @vitest-environment jsdom
 */
import { afterEach, describe, expect, it, vi } from 'vitest';
import { App } from '../src/app';

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe('App.start', () => {
  it('rejects with "WebGL is not available" when no WebGL context can be created', async () => {
    const asked: string[] = [];
    vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockImplementation(((id: string) => {
      asked.push(id);
      return null;
    }) as HTMLCanvasElement['getContext']);
    const fetchSpy = vi.fn();
    vi.stubGlobal('fetch', fetchSpy);

    const root = document.createElement('div');
    await expect(App.start(root)).rejects.toThrow('WebGL is not available');
    expect(asked).toEqual(expect.arrayContaining(['webgl2', 'webgl']));
    expect(fetchSpy).not.toHaveBeenCalled();
    expect(root.childElementCount).toBe(0);
  });
});
