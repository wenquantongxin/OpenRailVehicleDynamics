import { useEffect, useRef, useState } from 'react';
import type { FormEvent } from 'react';

import type { PlotRange, PropertySubject, SequencePlot } from '../service/vehicle_modeling_service_protocol.ts';
import type { VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';

const frame = { width: 680, height: 250, left: 74, right: 20, top: 15, bottom: 42 };
const plotWidth = frame.width - frame.left - frame.right;
const ticks = [0, 0.25, 0.5, 0.75, 1];

function axisLabel(axis: SequencePlot['horizontal']): string {
  return axis.unit ? `${titleText(axis.title)} (${axis.unit})` : titleText(axis.title);
}

function tickLabel(value: number): string {
  return Number(value.toPrecision(5)).toString();
}

function CurveFigure({ plot }: { plot: SequencePlot }) {
  const { width, height, left, top, bottom } = frame;
  const w = plotWidth;
  const h = height - top - bottom;
  let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const curve of plot.curves) {
    for (const [x, y] of curve.points) {
      xMin = Math.min(xMin, x);
      xMax = Math.max(xMax, x);
      yMin = Math.min(yMin, y);
      yMax = Math.max(yMax, y);
    }
  }
  let dx = xMax - xMin;
  let dy = yMax - yMin;
  if (plot.equalScale) {
    const unitsPerPixel = Math.max(dx / w, dy / h) || 1;
    dx = w * unitsPerPixel;
    dy = h * unitsPerPixel;
  } else {
    dx ||= 1;
    dy ||= 1;
  }
  xMin += (xMax - xMin - dx) / 2;
  yMin += (yMax - yMin - dy) / 2;
  const pixel = ([x, y]: PlotRange) => `${left + (x - xMin) / dx * w},${top + h - (y - yMin) / dy * h}`;
  return (
    <figure className="sequence-figure">
      <figcaption>{plot.curves.map((curve) => <span key={curve.title.en}><BilingualTitleText title={curve.title} /></span>)}</figcaption>
      {plot.note && <p><BilingualTitleText title={plot.note} /></p>}
      <svg viewBox={`0 0 ${width} ${height}`} role="img" aria-label={plot.curves.map((c) => titleText(c.title)).join(', ')}>
        {ticks.map((fraction) => {
          const x = left + w * fraction;
          const y = top + h * (1 - fraction);
          return (
            <g key={fraction}>
              <line x1={x} x2={x} y1={top} y2={top + h} />
              <line x1={left} x2={left + w} y1={y} y2={y} />
              <text x={x} y={top + h + 15} textAnchor="middle">{tickLabel(xMin + dx * fraction)}</text>
              <text x={left - 6} y={y} textAnchor="end" dominantBaseline="middle">{tickLabel(yMin + dy * fraction)}</text>
            </g>
          );
        })}
        {plot.curves.map((curve) => <polyline key={curve.title.en} points={curve.points.map(pixel).join(' ')} />)}
        <text x={left + w / 2} y={height - 3} textAnchor="middle">{axisLabel(plot.horizontal)}</text>
        <text transform={`translate(13 ${top + h / 2}) rotate(-90)`} textAnchor="middle">{axisLabel(plot.vertical)}</text>
      </svg>
    </figure>
  );
}

function RangeForm({ plot, apply }: { plot: SequencePlot; apply: (range: PlotRange | null) => void }) {
  const [start, setStart] = useState(String(plot.range[0]));
  const [end, setEnd] = useState(String(plot.range[1]));
  const from = Number(start), to = Number(end);
  const valid = start !== '' && end !== '' && Number.isFinite(from) && Number.isFinite(to) && from < to;
  const submit = (event: FormEvent) => {
    event.preventDefault();
    if (valid) apply([from, to]);
  };
  return (
    <form className="sequence-range" onSubmit={submit}>
      <span>{axisLabel(plot.parameter)}</span>
      <input aria-label="From 起" type="number" step="any" value={start} onChange={(event) => setStart(event.target.value)} />
      <span>–</span>
      <input aria-label="To 止" type="number" step="any" value={end} onChange={(event) => setEnd(event.target.value)} />
      <button className="chip" disabled={!valid}>Apply 应用</button>
      <button type="button" className="chip" onClick={() => apply(null)}>Full range 全范围</button>
    </form>
  );
}

export function SequencePlotView({ session, subject, revision }: {
  session: VehicleEditingSession; subject: PropertySubject; revision: number;
}) {
  const element = useRef<HTMLDivElement>(null);
  const [pixelIntervals, setPixelIntervals] = useState(0);
  const [range, setRange] = useState<PlotRange | null>(null);
  const [drawing, setDrawing] = useState<SequencePlot | null>(null);
  const [error, setError] = useState('');
  useEffect(() => {
    const observer = new ResizeObserver(([entry]) => {
      const scale = Math.min(entry!.contentRect.width / frame.width, 1);
      setPixelIntervals(Math.floor(plotWidth * scale));
    });
    observer.observe(element.current!);
    return () => observer.disconnect();
  }, []);
  useEffect(() => {
    if (pixelIntervals === 0) return;
    let current = true;
    session.samplePlot(subject, range, pixelIntervals + 1).then((plot) => {
      if (current) {
        setDrawing(plot);
        setError('');
      }
    }).catch((problem: Error) => {
      if (current) {
        setDrawing(null);
        setError(problem.message);
      }
    });
    return () => { current = false; };
  }, [session, subject, range, pixelIntervals, revision]);
  return (
    <div ref={element}>
      {drawing && <>
        <RangeForm key={drawing.range.join('/')} plot={drawing} apply={setRange} />
        <CurveFigure plot={drawing} />
      </>}
      {error && <div role="alert">{error} {range && <button className="chip" onClick={() => setRange(null)}>Full range 全范围</button>}</div>}
    </div>
  );
}
