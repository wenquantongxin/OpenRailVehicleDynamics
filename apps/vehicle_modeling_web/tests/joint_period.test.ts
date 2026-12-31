import assert from 'node:assert/strict';
import { test } from 'node:test';

import { measureOscillation } from '../src/agent/joint_period.ts';
import type { PlotRange } from '../src/service/vehicle_modeling_service_protocol.ts';

test('joint period uses interpolated crossings in one direction on the requested grid', () => {
  const raw: PlotRange[] = Array.from({ length: 121 }, (_, i) => [i / 20, 1 - Math.cos(Math.PI * i / 20)]);
  const motion = measureOscillation(raw, 0.05, 0.2);
  assert.equal(motion.analysisSamples, 31);
  assert.equal(motion.cycles, 2);
  assert.ok(Math.abs(motion.risingCrossings_s[0]! - 0.5) < 1e-10);
  assert.ok(Math.abs(motion.meanPeriod_s! - 2) < 1e-10);
});

test('incomplete, decimated or stationary motion cannot produce a period', () => {
  assert.equal(measureOscillation([[0, 2], [1, 2]], 1, 1).meanPeriod_s, null);
  assert.equal(measureOscillation([[0, 0], [1, 1], [2, 0]], 1, 1).meanPeriod_s, null);
  assert.throws(() => measureOscillation([[0, 2], [2, 3]], 1, 1), /不完整/);
  assert.throws(() => measureOscillation([[0, 2], [1, NaN]], 1, 1), /不完整/);
  assert.throws(() => measureOscillation([[0, 2], [1, 3]], 1, 0.25), /间隔/);
});
