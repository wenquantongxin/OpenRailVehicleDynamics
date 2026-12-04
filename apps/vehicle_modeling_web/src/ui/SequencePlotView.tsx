import { useEffect, useState } from 'react';

import type { PlotRange, PropertySubject, SequencePlot } from '../service/vehicle_modeling_service_protocol.ts';
import type { VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { CurvePlot, PlotRangeForm, usePlotPixelWidth } from './CurvePlot.tsx';

function axisLabel(axis: SequencePlot['horizontal']): string {
  return axis.unit ? `${titleText(axis.title)} (${axis.unit})` : titleText(axis.title);
}

export function SequencePlotView({ session, subject, revision }: {
  session: VehicleEditingSession; subject: PropertySubject; revision: number;
}) {
  const [element, pixelIntervals] = usePlotPixelWidth(true);
  const [range, setRange] = useState<PlotRange | null>(null);
  const [drawing, setDrawing] = useState<SequencePlot | null>(null);
  const [error, setError] = useState('');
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
        <PlotRangeForm key={drawing.range.join('/')} label={axisLabel(drawing.parameter)} range={drawing.range} apply={setRange} />
        <figure className="sequence-figure">
          <figcaption>{drawing.curves.map((curve) => <span key={curve.title.en}><BilingualTitleText title={curve.title} /></span>)}</figcaption>
          {drawing.note && <p><BilingualTitleText title={drawing.note} /></p>}
          <CurvePlot label={drawing.curves.map((curve) => titleText(curve.title)).join(', ')}
            horizontalLabel={axisLabel(drawing.horizontal)} verticalLabel={axisLabel(drawing.vertical)} equalScale={drawing.equalScale}
            series={drawing.curves.map((curve) => ({ segments: [curve.points] }))} />
        </figure>
      </>}
      {error && <div role="alert">{error} {range && <button className="chip" onClick={() => setRange(null)}>Full range 全范围</button>}</div>}
    </div>
  );
}
