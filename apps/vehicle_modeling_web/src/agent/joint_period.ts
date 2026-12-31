import type { PlotRange } from '../service/vehicle_modeling_service_protocol.ts';
import type { ResultCurvesSession } from '../session/result_curves_session.ts';

// Use equally spaced raw samples, never the display's decimated curve.
export function measureOscillation(points: PlotRange[], raw: number, interval: number) {
  const stride = Math.round(interval / raw);
  if (!(raw > 0 && interval > 0) || !Number.isSafeInteger(stride) || stride < 1 ||
      Math.abs(stride * raw - interval) > 1e-10 || points.length < 2 ||
      (points.length - 1) % stride || points.some(([t, q], i) =>
        !Number.isFinite(t) || Math.abs(t - i * raw) > 1e-9 || !Number.isFinite(q))) {
    throw new Error('关节角原始样本不完整或时间间隔不匹配。');
  }
  const samples = points.filter((_, i) => i % stride === 0);
  let min = Infinity, max = -Infinity;
  for (const [, q] of samples) {
    min = Math.min(min, q);
    max = Math.max(max, q);
  }
  const mid = (min + max) / 2;
  const crossings: number[] = [];
  for (let i = 1; i < samples.length; ++i) {
    const [t, q] = samples[i - 1]!;
    const [nextT, next] = samples[i]!;
    if (q < mid && next >= mid) crossings.push(t + (mid - q) * (nextT - t) / (next - q));
  }
  const periods = crossings.slice(1).map((t, i) => t - crossings[i]!);
  return {
    rawInterval_s: raw, rawSamples: points.length, analysisInterval_s: interval, analysisSamples: samples.length,
    min_rad: min, max_rad: max, mid_rad: mid, risingCrossings_s: crossings.slice(0, 12),
    cycles: periods.length, periods_s: periods.slice(0, 11),
    meanPeriod_s: periods.length ? periods.reduce((sum, p) => sum + p, 0) / periods.length : null,
  };
}

export async function readJointMotion(results: ResultCurvesSession, directory: string, name: string,
    samples: number, raw: number, interval: number) {
  await results.open(directory);
  const table = 'continuous_states.tsv';
  if (results.state.directory !== directory || !results.state.tables.includes(table)) throw new Error('未找到连续状态表。');
  if (results.state.table !== table) await results.selectTable(table);
  const index = results.state.channels.findIndex(c => c.object === name && c.quantity === 'joint_angle' && c.unit === 'rad');
  if (index < 0 || results.state.directory !== directory) throw new Error('未找到该关节的角度通道。');
  results.selectObject(name);
  await results.setPixelWidth(samples);
  await results.toggleChannel(index);
  const { curves, directory: opened, error, frame } = results.state;
  const segments = curves.get(index);
  if (error || opened !== directory || segments?.length !== 1 || segments[0]?.length !== samples) {
    throw new Error(error ?? '无法读取完整的关节角时序。');
  }
  return { replay: !!frame, ...measureOscillation(segments[0], raw, interval) };
}
