/**
 * @file format.test.ts
 * @brief HUD number formats: speed in mph (1 dp) and km/h (0 dp), g with 2 dp and an explicit sign.
 */
import { describe, expect, it } from 'vitest';
import { formatG, formatSpeed } from '../src/ui/format';

describe('formatSpeed', () => {
  it('converts m/s to mph (1 dp) and km/h (0 dp)', () => {
    expect(formatSpeed(32.6)).toEqual({ mph: '72.9', kmh: '117' });
  });

  it('shows zero as 0.0 mph and 0 km/h', () => {
    expect(formatSpeed(0)).toEqual({ mph: '0.0', kmh: '0' });
  });

  it('never shows a negative zero', () => {
    expect(formatSpeed(-1e-9)).toEqual({ mph: '0.0', kmh: '0' });
  });
});

describe('formatG', () => {
  it('uses 2 decimals and an explicit sign', () => {
    expect(formatG(-0.234)).toBe('-0.23');
    expect(formatG(1)).toBe('+1.00');
    expect(formatG(0.005)).toBe('+0.01');
  });

  it('prints zero (and values that round to zero) as +0.00', () => {
    expect(formatG(0)).toBe('+0.00');
    expect(formatG(-0.001)).toBe('+0.00');
  });
});
