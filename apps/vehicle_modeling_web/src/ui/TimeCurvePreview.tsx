import { createContext, useContext, useEffect, useState } from 'react';

import type { BilingualTitle, PlotRange, TimeCurve, TimeCurvePlot, TimeValueDescription } from '../service/vehicle_modeling_service_protocol.ts';
import type { VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { CurvePlot, PlotRangeForm, usePlotPixelWidth } from './CurvePlot.tsx';
import { FieldRefusalMessage } from './FieldRefusalMessage.tsx';

// Both the creation form and the selected element use the panel's current kind.
export const TimeCurveSource = createContext<{
  kind: string;
  preview: VehicleEditingSession['previewTimeCurve'];
} | null>(null);

export interface PreviewRequest { value: TimeCurve; range: PlotRange | null }

interface Drawing {
  request: PreviewRequest;
  plot?: TimeCurvePlot;
  error?: { message: string; messageZh: string | null };
}

export function TimeCurvePreview({ description, elementName, request, extent, disabled, invalidate, draw }: {
  description: TimeValueDescription;
  elementName?: string;
  request: PreviewRequest | null;
  extent: PlotRange | null;
  disabled: boolean;
  invalidate: () => void;
  draw: (range: PlotRange | null) => void;
}) {
  const { kind, preview } = useContext(TimeCurveSource)!;
  const [container, width] = usePlotPixelWidth();
  const [drawing, setDrawing] = useState<Drawing | null>(null);
  useEffect(() => {
    if (!request || !width) return;
    let current = true;
    preview(kind, elementName, description.name, request.value, request.range, width).then((result) => {
      if (current) setDrawing({ request, ...result });
    }).catch((error: Error) => {
      if (current) setDrawing({ request, error: { message: error.message, messageZh: '未能读取预览。' } });
    });
    return () => { current = false; };
  }, [request, width, preview, kind, elementName, description.name]);

  const time = titleText(description.timeTitle);
  const label = <>Preview <span className="zh">预览</span></>;
  const answer = drawing?.request === request ? drawing : null;
  const plot = answer?.plot;
  const chart = (title: BilingualTitle, segments: PlotRange[][], dots: PlotRange[]) =>
    <figure>
      <figcaption><BilingualTitleText title={title} /></figcaption>
      <CurvePlot label={titleText(title)} horizontalLabel={time} verticalLabel="" pixelWidth={width}
        series={[{ segments }, { segments: dots.map((point) => [point]) }]} />
    </figure>;
  return <div className="time-preview" ref={container} inert={disabled} onChange={invalidate}
    onSubmit={(event) => event.stopPropagation()}>
    {extent ? <PlotRangeForm key={extent.join('/')} label={<BilingualTitleText title={description.timeTitle} />} range={extent}
      applyLabel={label} resetLabel={<>Full table <span className="zh">全表</span></>} apply={draw} />
      : <button type="button" className="chip" onClick={() => draw(null)}>{label}</button>}
    {!request ? <p role="status">Preview out of date <span className="zh">预览待更新</span></p>
      : answer?.error ? <FieldRefusalMessage {...answer.error} />
      : plot ? <>
        {chart(description.title, [plot.values], plot.nodes)}
        {description.derivativeTitle && chart(description.derivativeTitle, plot.derivativeSegments, plot.derivativeEndpoints)}
      </> : <p role="status">Drawing… <span className="zh">正在绘图…</span></p>}
  </div>;
}
