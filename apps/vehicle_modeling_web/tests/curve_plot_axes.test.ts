import assert from 'node:assert/strict';
import { test } from 'node:test';

import { curvePlotAxes } from '../src/ui/curve_plot_axes.ts';

test('both axes use decimal multiples, keeping the time window and enclosing the force range', () => {
  const { horizontal, vertical } = curvePlotAxes([0, 15], [-14180, -3807], 640, 200);
  assert.deepEqual(horizontal, { min: 0, max: 15, ticks: [0, 2, 4, 6, 8, 10, 12, 14] });
  assert.deepEqual(vertical, { min: -15000, max: 0, ticks: [-15000, -10000, -5000, 0] });
});

test('decimal ticks include exact endpoints and keep distinct labels across zero at small scales', () => {
  const { horizontal, vertical } = curvePlotAxes([0.3, 0.9], [-2e-14, 1.1e-14], 640, 200);
  assert.deepEqual(horizontal.ticks.map(String), ['0.3', '0.4', '0.5', '0.6', '0.7', '0.8', '0.9']);
  assert.deepEqual(vertical.ticks.map(String), ['-2e-14', '-1e-14', '0', '1e-14', '2e-14']);
  const offset = curvePlotAxes([1e9, 1e9 + 1e-6], [0, 1], 640, 200);
  assert.deepEqual(offset.horizontal.ticks, [1e9, 1e9 + 5e-7, 1e9 + 1e-6]);
});

test('a single sample keeps its time, and a constant series has room above and below', () => {
  for (const value of [0, 1.435, -1.435, 2e-9]) {
    const { horizontal, vertical } = curvePlotAxes([3.7, 3.7], [value, value], 640, 200);
    assert.deepEqual(horizontal, { min: 3.7, max: 3.7, ticks: [3.7] });
    assert.ok(vertical.min < value && value < vertical.max);
    assert.equal(vertical.ticks[0], vertical.min);
    assert.equal(vertical.ticks.at(-1), vertical.max);
  }
});

test('plan view fits the line on equal scales while placing ticks within both displayed ranges', () => {
  const { horizontal, vertical } = curvePlotAxes([-1, 14], [-1, 52], 640, 200, true);
  assert.equal((horizontal.max - horizontal.min) / 640, (vertical.max - vertical.min) / 200);
  assert.ok(horizontal.min < -1 && horizontal.max > 14);
  assert.deepEqual(horizontal.ticks, [-50, 0, 50]);
  assert.deepEqual(vertical, { min: -1, max: 52, ticks: [0, 20, 40] });
});
