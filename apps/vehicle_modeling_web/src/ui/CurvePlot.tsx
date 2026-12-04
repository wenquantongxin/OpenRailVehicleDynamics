import { memo, useEffect, useId, useState, type PointerEvent } from 'react';

import type { PlotRange } from '../service/vehicle_modeling_service_protocol.ts';

const frame = { width: 680, left: 92, right: 20, top: 15, bottom: 42, height: 250 };
const axisMargin = frame.left + frame.right;
const plotHeight = frame.height - frame.top - frame.bottom;
const ticks = [0, 0.25, 0.5, 0.75, 1];

export function usePlotPixelWidth(fixedFrame = false) {
  const [container, setContainer] = useState<HTMLDivElement | null>(null);
  const [width, setWidth] = useState(0);
  useEffect(() => {
    if (!container) return;
    const observer = new ResizeObserver(([entry]) => {
      const available = entry!.contentRect.width;
      const plotWidth = fixedFrame ? (frame.width - axisMargin) * Math.min(available / frame.width, 1) : available - axisMargin;
      setWidth(Math.max(0, Math.floor(plotWidth)));
    });
    observer.observe(container);
    return () => observer.disconnect();
  }, [container, fixedFrame]);
  return [setContainer, width] as const;
}

interface PlotSeries { segments: PlotRange[][] }
interface PlotInteraction {
  range: PlotRange;
  cursor: number;
  onCursor: (position: number) => void;
  onZoom: (range: PlotRange) => void;
}

function tickLabel(value: number, span: number): string {
  const precision = Math.max(5, Math.ceil(Math.log10(Math.abs(value) / span)) + 2);
  return Number(value.toPrecision(Math.min(precision, 16))).toString();
}

/** Drag the cursor to scrub, or drag the plot to select an interval. */
function PlotSelection({ interaction, width }: { interaction: PlotInteraction; width: number }) {
  const [drag, setDrag] = useState<PlotRange | null>(null);
  const [start, end] = interaction.range;
  const cursorX = frame.left + (interaction.cursor - start) / (end - start || 1) * width;
  const localX = (event: PointerEvent<SVGGraphicsElement>) => {
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(event.currentTarget.getScreenCTM()!.inverse());
    return Math.max(0, Math.min(width, point.x - frame.left));
  };
  const timeAt = (x: number) => start + x / width * (end - start);
  return <>
    {drag && <rect className="plot-selection" x={frame.left + Math.min(...drag)} y={frame.top}
      width={Math.abs(drag[1] - drag[0])} height={plotHeight} />}
    <rect className="plot-pointer-surface" x={frame.left} y={frame.top} width={width} height={plotHeight}
      onPointerDown={(event) => {
        if (event.button !== 0 || !event.isPrimary) return;
        event.currentTarget.setPointerCapture(event.pointerId);
        const x = localX(event);
        setDrag([x, x]);
      }}
      onPointerMove={(event) => { if (drag && event.isPrimary) setDrag([drag[0], localX(event)]); }}
      onPointerUp={(event) => {
        if (!drag || !event.isPrimary) return;
        const x = localX(event);
        setDrag(null);
        if (Math.abs(x - drag[0]) < 3) interaction.onCursor(timeAt(x));
        else interaction.onZoom([timeAt(Math.min(drag[0], x)), timeAt(Math.max(drag[0], x))]);
      }}
      onLostPointerCapture={() => setDrag(null)} />
    {interaction.cursor >= start && interaction.cursor <= end && <g>
      <line className="plot-cursor" x1={cursorX} x2={cursorX} y1={frame.top} y2={frame.top + plotHeight} />
      <line className="plot-cursor-handle" x1={cursorX} x2={cursorX} y1={frame.top} y2={frame.top + plotHeight}
        onPointerDown={(event) => {
          if (event.button !== 0 || !event.isPrimary) return;
          event.currentTarget.setPointerCapture(event.pointerId);
          interaction.onCursor(interaction.cursor);
        }}
        onPointerMove={(event) => {
          if (event.currentTarget.hasPointerCapture(event.pointerId)) interaction.onCursor(timeAt(localX(event)));
        }}
      />
    </g>}
  </>;
}

interface PlotContentProps {
  horizontalLabel: string; verticalLabel: string; series: PlotSeries[]; equalScale?: boolean;
}
const PlotContent = memo(function PlotContent({ horizontalLabel, verticalLabel, series, equalScale, range, width }:
  PlotContentProps & { range?: PlotRange; width: number }) {
  const clip = useId();
  let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const curve of series) {
    for (const segment of curve.segments) {
      for (const [x, y] of segment) {
        xMin = Math.min(xMin, x);
        xMax = Math.max(xMax, x);
        yMin = Math.min(yMin, y);
        yMax = Math.max(yMax, y);
      }
    }
  }
  const hasPoints = yMin !== Infinity;
  if (!hasPoints) { xMin = yMin = 0; xMax = yMax = 1; }
  if (range) [xMin, xMax] = range;
  let dx = xMax - xMin, dy = yMax - yMin;
  if (equalScale) {
    const unitsPerPixel = Math.max(dx / width, dy / plotHeight) || 1;
    dx = width * unitsPerPixel;
    dy = plotHeight * unitsPerPixel;
  } else {
    dx ||= 1;
    dy ||= 1;
  }
  xMin += (xMax - xMin - dx) / 2;
  yMin += (yMax - yMin - dy) / 2;
  const pixelX = (x: number) => frame.left + (x - xMin) / dx * width;
  const pixelY = (y: number) => frame.top + plotHeight - (y - yMin) / dy * plotHeight;
  return <>
    <defs><clipPath id={clip}><rect x={frame.left - 2} y={frame.top - 2} width={width + 4} height={plotHeight + 4} /></clipPath></defs>
    {ticks.map((fraction) => {
      const x = frame.left + width * fraction, y = frame.top + plotHeight * (1 - fraction);
      return <g className="plot-grid" key={fraction}>
        <line x1={x} x2={x} y1={frame.top} y2={frame.top + plotHeight} />
        <text x={x} y={frame.top + plotHeight + 15} textAnchor={fraction === 1 ? 'end' : 'middle'}>{tickLabel(xMin + dx * fraction, dx)}</text>
        {hasPoints && <>
          <line x1={frame.left} x2={frame.left + width} y1={y} y2={y} />
          <text x={frame.left - 6} y={y} textAnchor="end" dominantBaseline="middle">{tickLabel(yMin + dy * fraction, dy)}</text>
        </>}
      </g>;
    })}
    <g clipPath={`url(#${clip})`}>
      {series.map((curve, index) => <g className="plot-series" key={index}>
        {curve.segments.map((segment, part) => segment.length === 1
          ? <circle key={part} cx={pixelX(segment[0]![0])} cy={pixelY(segment[0]![1])} r={2.5} />
          : <polyline key={part} points={segment.map(([x, y]) => `${pixelX(x)},${pixelY(y)}`).join(' ')} />)}
      </g>)}
    </g>
    {!hasPoints && <text x={frame.left + width / 2} y={frame.top + plotHeight / 2} textAnchor="middle">No samples in window 此时间窗内无采样点</text>}
    <text x={frame.left + width / 2} y={frame.height - 3} textAnchor="middle">{horizontalLabel}</text>
    <text transform={`translate(13 ${frame.top + plotHeight / 2}) rotate(-90)`} textAnchor="middle">{verticalLabel}</text>
  </>;
});

export function CurvePlot({ label, pixelWidth, interaction, ...content }: PlotContentProps & {
  label: string; pixelWidth?: number; interaction?: PlotInteraction;
}) {
  const width = pixelWidth ?? frame.width - axisMargin;
  return <svg className="curve-plot" viewBox={`0 0 ${width + axisMargin} ${frame.height}`} role="img" aria-label={label}>
    <PlotContent {...content} range={interaction?.range} width={width} />
    {interaction && <PlotSelection interaction={interaction} width={width} />}
  </svg>;
}

export function PlotRangeForm({ label, range, limits, resetLabel = 'Full range 全范围', apply }: {
  label: string; range: PlotRange; limits?: PlotRange; resetLabel?: string; apply: (range: PlotRange | null) => void;
}) {
  const [start, setStart] = useState(String(range[0]));
  const [end, setEnd] = useState(String(range[1]));
  const from = Number(start), to = Number(end);
  const valid = start !== '' && end !== '' && Number.isFinite(from) && Number.isFinite(to) && from < to &&
    (!limits || (from >= limits[0] && to <= limits[1]));
  return (
    <form className="sequence-range" onSubmit={(event) => { event.preventDefault(); if (valid) apply([from, to]); }}>
      <span>{label}</span>
      <input aria-label="From 起" type="number" step="any" min={limits?.[0]} max={limits?.[1]} value={start} onChange={(event) => setStart(event.target.value)} />
      <span>–</span>
      <input aria-label="To 止" type="number" step="any" min={limits?.[0]} max={limits?.[1]} value={end} onChange={(event) => setEnd(event.target.value)} />
      <button className="chip" disabled={!valid}>Apply 应用</button>
      <button type="button" className="chip" onClick={() => { setStart(String(range[0])); setEnd(String(range[1])); apply(null); }}>{resetLabel}</button>
    </form>
  );
}
