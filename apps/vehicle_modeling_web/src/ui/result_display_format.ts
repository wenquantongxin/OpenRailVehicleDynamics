const seconds = new Intl.NumberFormat('en', { maximumFractionDigits: 4, useGrouping: false });
const curveValue = new Intl.NumberFormat('en', { maximumSignificantDigits: 6, useGrouping: false });

export function formatResultTime(time: number, unit: 'seconds' | 'nanoseconds' = 'seconds'): string {
  return seconds.format(unit === 'nanoseconds' ? time / 1e9 : time);
}

export function formatResultValue(value: number): string {
  return curveValue.format(value);
}
