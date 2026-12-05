/**
 * @file palette.ts
 * @brief The ride's colours as sRGB hex values (spec 6.4). `THREE.Color.setHex` interprets them
 *        as sRGB and converts to the linear working space, so use them through Three.js colours.
 */

/** Names of the palette entries. */
export type PaletteKey =
  | 'rail'
  | 'liftTrack'
  | 'support'
  | 'pier'
  | 'car'
  | 'seat'
  | 'noseRed'
  | 'noseYellow'
  | 'ground'
  | 'skyTop'
  | 'skyHorizon';

/** sRGB hex colour for every painted element. */
export const PALETTE: Readonly<Record<PaletteKey, number>> = {
  rail: 0xe07a6a, // main track rails and spine (salmon)
  liftTrack: 0x6e1e28, // lift and station track (maroon)
  support: 0x7fb8e0, // steel supports (light blue)
  pier: 0x8c8c8c, // concrete piers
  car: 0x1d4fb8,
  seat: 0x111111,
  noseRed: 0xc8102e,
  noseYellow: 0xf2c200,
  ground: 0x5e8c46,
  skyTop: 0x8fb6d9, // zenith
  skyHorizon: 0xdde6ee,
};
