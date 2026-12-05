import assert from 'node:assert/strict';
import { test } from 'node:test';

import { formatResultTime, formatResultValue } from '../src/ui/result_display_format.ts';

test('result times in seconds and nanoseconds share up to four decimal places', () => {
  assert.equal(formatResultTime(0), '0');
  assert.equal(formatResultTime(1, 'nanoseconds'), '0');
  assert.equal(formatResultTime(500_000, 'nanoseconds'), '0.0005');
  assert.equal(formatResultTime(926_963_453, 'nanoseconds'), '0.927');
  assert.equal(formatResultTime(0.926963453), '0.927');
  assert.equal(formatResultTime(-12.34567), '-12.3457');
  assert.equal(formatResultTime(12_345.60001), '12345.6');
});

test('curve values show up to six significant digits without grouping or trailing fractional zeros', () => {
  assert.equal(formatResultValue(-0.01246857911738546), '-0.0124686');
  assert.equal(formatResultValue(21_662.378), '21662.4');
  assert.equal(formatResultValue(1.23456789e-9), '0.00000000123457');
  assert.equal(formatResultValue(123_456_789), '123457000');
  assert.equal(formatResultValue(1.23000004), '1.23');
  assert.equal(formatResultValue(0), '0');
});
