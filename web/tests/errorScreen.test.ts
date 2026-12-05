/**
 * @file errorScreen.test.ts
 * @brief The full-page error screen names the cause and hides the loading and app elements.
 * @vitest-environment jsdom
 */
import { beforeEach, describe, expect, it } from 'vitest';
import { showError } from '../src/ui/errorScreen';

beforeEach(() => {
  document.body.innerHTML =
    '<div id="loading"></div><div id="error" hidden></div><div id="app"><canvas></canvas></div>';
});

describe('showError', () => {
  it('shows the message and hides the loading and app elements', () => {
    showError(new Error('boom: it broke'));
    const error = document.getElementById('error');
    expect(error?.hidden).toBe(false);
    expect(error?.textContent).toContain('boom: it broke');
    expect(document.getElementById('app')?.hidden).toBe(true);
    expect(document.getElementById('loading')?.hidden).toBe(true);
  });

  it('stringifies a non-Error value', () => {
    showError('plain text');
    expect(document.getElementById('error')?.textContent).toContain('plain text');
  });
});
