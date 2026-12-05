/**
 * @file renderTarget.test.ts
 * @brief The composer's render-target format and MSAA sample count must follow what the browser's
 *        WebGL2 context can actually render to.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { composerTargetOptions, MSAA_SAMPLES, type TargetProbe } from '../src/renderTarget';

const GL_RENDERBUFFER = 0x8d41;
const GL_RGBA16F = 0x881a;
const GL_SAMPLES = 0x80a9;

/**
 * A probe whose extensions are `exts` and whose RGBA16F supports `samples` (descending); `null`
 * mimics the query on a lost context.
 */
function probe(exts: string[], samples: number[] | null): TargetProbe & { queries: number[][] } {
  const queries: number[][] = [];
  return {
    queries,
    extensions: { has: (name: string): boolean => exts.includes(name) },
    getContext: () => ({
      RENDERBUFFER: GL_RENDERBUFFER,
      RGBA16F: GL_RGBA16F,
      SAMPLES: GL_SAMPLES,
      getInternalformatParameter: (
        target: number,
        format: number,
        pname: number,
      ): Int32Array | null => {
        queries.push([target, format, pname]);
        return samples === null ? null : Int32Array.from(samples);
      },
    }),
  };
}

describe('composerTargetOptions', () => {
  it('uses half float with the largest supported sample count when colour float renders', () => {
    const opts = composerTargetOptions(probe(['EXT_color_buffer_float'], [8, 4, 2, 1]));
    expect(opts).toEqual({ type: THREE.HalfFloatType, samples: 4 });
  });

  it('accepts EXT_color_buffer_half_float on its own', () => {
    const opts = composerTargetOptions(probe(['EXT_color_buffer_half_float'], [4]));
    expect(opts.type).toBe(THREE.HalfFloatType);
  });

  it('queries the RGBA16F renderbuffer sample counts', () => {
    const p = probe(['EXT_color_buffer_float'], [4]);
    composerTargetOptions(p);
    expect(p.queries).toEqual([[GL_RENDERBUFFER, GL_RGBA16F, GL_SAMPLES]]);
  });

  it('clamps to the largest supported count not above the request', () => {
    expect(composerTargetOptions(probe(['EXT_color_buffer_float'], [16, 8, 2])).samples).toBe(2);
  });

  it('uses no MSAA when RGBA16F supports no multisampling', () => {
    const opts = composerTargetOptions(probe(['EXT_color_buffer_float'], []));
    expect(opts).toEqual({ type: THREE.HalfFloatType, samples: 0 });
  });

  it('uses no MSAA when the sample query returns null (context lost at startup)', () => {
    const opts = composerTargetOptions(probe(['EXT_color_buffer_float'], null));
    expect(opts).toEqual({ type: THREE.HalfFloatType, samples: 0 });
  });

  it('uses no MSAA on a context without the sample query (WebGL1)', () => {
    const p: TargetProbe = {
      extensions: { has: (): boolean => true },
      getContext: () => ({}) as WebGLRenderingContext,
    };
    expect(composerTargetOptions(p)).toEqual({ type: THREE.HalfFloatType, samples: 0 });
  });

  it('falls back to 8-bit with MSAA when neither float extension exists', () => {
    const p = probe([], [4]);
    const opts = composerTargetOptions(p);
    expect(opts).toEqual({ type: THREE.UnsignedByteType, samples: MSAA_SAMPLES });
    expect(p.queries).toEqual([]); // RGBA8 multisampling is guaranteed; nothing to ask.
  });
});
