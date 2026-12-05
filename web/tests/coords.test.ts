/**
 * @file coords.test.ts
 * @brief The one sim -> Three.js coordinate mapping: (x, y, z) -> (x, z, -y).
 */
import { describe, expect, it } from 'vitest';
import { toThree } from '../src/scene/coords';

describe('toThree', () => {
  it('maps sim (x east, y north, z up) to Three (x, z, -y)', () => {
    const v = toThree(1, 2, 3);
    expect([v.x, v.y, v.z]).toEqual([1, 3, -2]);
  });

  it('puts sim up on Three +y and sim north on Three -z', () => {
    expect(toThree(0, 0, 1).y).toBe(1);
    expect(toThree(0, 1, 0).z).toBe(-1);
  });
});
