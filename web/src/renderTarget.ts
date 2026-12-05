/**
 * @file renderTarget.ts
 * @brief Picks the composer's render-target format and MSAA sample count from what the browser's
 *        WebGL2 context can render to. A WebGL2 browser may lack both colour-float extensions,
 *        and RGBA16F need not support multisampling, so neither can be assumed.
 */
import * as THREE from 'three';

/** MSAA samples wanted on the composer's target (the composer bypasses the canvas antialiasing). */
export const MSAA_SAMPLES = 4;

/** The slice of a WebGL2 context used to list the sample counts of RGBA16F renderbuffers. */
export interface SampleQueryContext {
  readonly RENDERBUFFER: number;
  readonly RGBA16F: number;
  readonly SAMPLES: number;
  /** Returns `null` on a lost context (WebGL2 spec), so callers must not assume an array. */
  getInternalformatParameter(
    target: number,
    internalformat: number,
    pname: number,
  ): Int32Array | null;
}

/** The slice of `THREE.WebGLRenderer` used here (so tests need no GL context). */
export interface TargetProbe {
  readonly extensions: { has(name: string): boolean };
  getContext(): SampleQueryContext | WebGLRenderingContext;
}

/** Type and sample count for the composer's `WebGLRenderTarget`. */
export interface TargetOptions {
  type: typeof THREE.HalfFloatType | typeof THREE.UnsignedByteType;
  samples: number;
}

/**
 * Half float only where colour rendering to it is available (either extension), with the largest
 * RGBA16F sample count not above MSAA_SAMPLES (0 if there is none); otherwise 8-bit, whose
 * 4 samples WebGL2 guarantees.
 */
export function composerTargetOptions(renderer: TargetProbe): TargetOptions {
  const halfFloat =
    renderer.extensions.has('EXT_color_buffer_float') ||
    renderer.extensions.has('EXT_color_buffer_half_float');
  if (!halfFloat) return { type: THREE.UnsignedByteType, samples: MSAA_SAMPLES };
  const gl = renderer.getContext();
  // A WebGL1 context has no renderbuffer sample query (and no multisampled targets).
  if (!('getInternalformatParameter' in gl)) return { type: THREE.HalfFloatType, samples: 0 };
  const supported = gl.getInternalformatParameter(gl.RENDERBUFFER, gl.RGBA16F, gl.SAMPLES);
  // A context lost before startup answers null: treat it as "no multisampling".
  const usable = Array.from(supported ?? []).filter((count) => count <= MSAA_SAMPLES);
  return { type: THREE.HalfFloatType, samples: usable.length > 0 ? Math.max(...usable) : 0 };
}
