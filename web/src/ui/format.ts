/**
 * @file format.ts
 * @brief HUD number formats (spec 6.4): speed in mph (1 dp) and km/h (0 dp), g with 2 dp and an
 *        explicit sign.
 */

/** Metres per second to miles per hour. */
const MPS_TO_MPH = 2.2369362920544025;
/** Metres per second to kilometres per hour. */
const MPS_TO_KMH = 3.6;

/** Replace a negative zero ("-0.0") so a stationary train never shows a minus sign. */
function unsignedZero(text: string): string {
  return /^-0(\.0+)?$/.test(text) ? text.slice(1) : text;
}

/** Speed in mph (1 decimal) and km/h (0 decimals). */
export function formatSpeed(mps: number): { mph: string; kmh: string } {
  return {
    mph: unsignedZero((mps * MPS_TO_MPH).toFixed(1)),
    kmh: unsignedZero((mps * MPS_TO_KMH).toFixed(0)),
  };
}

/** A g value with 2 decimals and an explicit sign: `+1.00`, `-0.23`, `+0.00`. */
export function formatG(g: number): string {
  const text = unsignedZero(g.toFixed(2));
  return text.startsWith('-') ? text : `+${text}`;
}
