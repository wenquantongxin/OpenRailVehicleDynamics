import type { PlotRange } from '../service/vehicle_modeling_service_protocol.ts';

function plotAxis([min, max]: PlotRange, intervals: number, extend: boolean) {
  if (min === max) {
    if (!extend) return { min, max, ticks: [min] };
    const padding = Math.abs(min) * 0.05 || 0.5;
    min -= padding;
    max += padding;
  }
  const spacing = Math.max((max - min) / intervals, Number.EPSILON * Math.max(Math.abs(min), Math.abs(max)), Number.MIN_VALUE);
  const exponent = Math.floor(Math.log10(spacing));
  const fraction = spacing / 10 ** exponent;
  const multiple = fraction <= 1 ? 1 : fraction <= 2 ? 2 : fraction <= 5 ? 5 : 10;
  // Express the index in units of the next decade. Dividing keeps its decimal
  // coefficient precise even when a narrow window lies far from zero.
  const ticksPerDecade = 10 / multiple;
  const tick = (index: number) => Number(`${index / ticksPerDecade}e${exponent + 1}`);
  const step = tick(1);
  let first = Math.round(min / step), last = Math.round(max / step);
  if (extend) {
    if (tick(first) > min) --first;
    if (tick(last) < max) ++last;
    min = tick(first);
    max = tick(last);
  } else {
    if (tick(first) < min) ++first;
    if (tick(last) > max) --last;
  }
  return { min, max, ticks: Array.from({ length: last - first + 1 }, (_, i) => tick(first + i)) };
}

export function curvePlotAxes(x: PlotRange, y: PlotRange, width: number, height: number, equalScale = false) {
  if (equalScale) {
    const dx = x[1] - x[0], dy = y[1] - y[0];
    const unitsPerPixel = Math.max(dx / width, dy / height) || 1;
    const padX = (width * unitsPerPixel - dx) / 2, padY = (height * unitsPerPixel - dy) / 2;
    x = [x[0] - padX, x[1] + padX];
    y = [y[0] - padY, y[1] + padY];
  }
  const horizontal = plotAxis(x, Math.max(1, Math.min(8, Math.floor(width / 64))), false);
  const vertical = plotAxis(y, 5, !equalScale);
  return { horizontal, vertical };
}
