import { useEffect, useRef, useState, type ReactNode } from 'react';

import { viewPresets, type ViewPreset } from '../scene/vehicle_model_view_camera_presets.ts';
import { viewColors } from '../scene/vehicle_model_view_colors_and_materials.ts';
import { VehicleModelViewport } from '../scene/vehicle_model_viewport.ts';
import type { PartsDisplay, SceneDisplay } from '../scene/vehicle_preview_scene.ts';
import type { ElementKindDescription, ElementReference, Preview, VisualGeometry } from '../service/vehicle_modeling_service_protocol.ts';
import type { OpenedVehicle } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { IconButton } from './IconButton.tsx';
import { ToolbarIcon } from './ToolbarIcon.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';

// The 3D view with its controls: view presets, how body parts are shown, the
// marker switches, a legend, and a badge when the drawing is older than
// the project. The camera frames the vehicle when opened and refits the current
// direction on an edit that moves the whole vehicle. Without WebGL the view says so, and the panels around it
// work as before.

const presetNames: Record<ViewPreset, { en: string; zh: string }> = {
  overview: { en: 'Overview', zh: '全景' },
  side: { en: 'Side', zh: '侧视' },
  plan: { en: 'Plan', zh: '俯视' },
  front: { en: 'Front', zh: '正面' },
};

const partsModes: { mode: PartsDisplay; en: string; zh: string }[] = [
  { mode: 'solid', en: 'Solid', zh: '实体' },
  { mode: 'xray', en: 'X-ray', zh: '透视' },
  { mode: 'hidden', en: 'Hidden', zh: '隐藏' },
];

export function VehicleModelView(props: {
  vehicle: OpenedVehicle | null;
  display: SceneDisplay;
  setDisplay: (display: SceneDisplay) => void;
  visualGeometry: VisualGeometry | null;
  preview: Preview | null;
  stale: boolean;
  selection: ElementReference | null;
  /** The latest check's refusals, shown while there is no drawing. */
  checkRefusals: ReactNode;
  /** The element kinds with their titles, which name a drawing under the pointer. */
  kinds: readonly ElementKindDescription[];
  onPick: (element: ElementReference | null) => void;
  /** Shown over the view, such as the sequence editor. */
  children?: ReactNode;
}) {
  const { vehicle, preview, visualGeometry, display, setDisplay } = props;
  const container = useRef<HTMLDivElement>(null);
  const viewport = useRef<VehicleModelViewport | null>(null);
  const shownVehicle = useRef<OpenedVehicle | null>(null);
  const onPick = useRef(props.onPick);
  onPick.current = props.onPick;
  const kinds = useRef(props.kinds);
  kinds.current = props.kinds;
  const [viewFailure, setViewFailure] = useState<string | null>(null);
  const [hasDrawing, setHasDrawing] = useState(false);
  const [drawingFailure, setDrawingFailure] = useState<string | null>(null);

  useEffect(() => {
    let created: VehicleModelViewport;
    try {
      created = new VehicleModelViewport(container.current!, {
        // A click on empty space clears the selection.
        pick: (element) => onPick.current(element),
        describe: (element) => `${elementKindTitle(kinds.current, element.kind).en} · ${element.name}`,
      });
    } catch (error) {
      setViewFailure(error instanceof Error ? error.message : String(error));
      return;
    }
    viewport.current = created;
    return () => {
      created.dispose();
      viewport.current = null;
      shownVehicle.current = null;
    };
  }, []);

  useEffect(() => {
    const view = viewport.current;
    if (view === null) return;
    try {
      setHasDrawing(view.showPreview(preview, visualGeometry, shownVehicle.current !== vehicle));
      setDrawingFailure(null);
      shownVehicle.current = vehicle;
    } catch (error) {
      view.showPreview(null, null, false);
      setHasDrawing(false);
      setDrawingFailure(error instanceof Error ? error.message : String(error));
    }
  }, [vehicle, preview, visualGeometry]);

  useEffect(() => {
    viewport.current?.setHighlight(props.selection);
  }, [props.selection]);

  useEffect(() => {
    viewport.current?.setDisplay(display);
  }, [display]);

  return (
    <main className="view-area">
      <div className="viewport" ref={container} />
      {viewFailure !== null && (
        <div className="view-notice failure" role="alert">
          3D view unavailable. <span className="zh">三维视图不可用。</span>
          <span className="detail">{viewFailure}</span>
        </div>
      )}
      {viewFailure === null && preview !== null && hasDrawing && (
        <>
          <div className="view-toolbars">
            <div className="view-toolbar" role="group" aria-label="View 视角">
              {viewPresets.map((preset) =>
                <IconButton key={preset} icon={preset} {...presetNames[preset]} onClick={() => viewport.current?.frameView(preset)} />)}
            </div>
            <div className="view-toolbar" role="group" aria-label="Display 显示">
              <div className="parts-modes" role="radiogroup" aria-label="Body parts">
                {partsModes.map(({ mode, en, zh }) =>
                  <IconButton key={mode} icon={mode} en={en} zh={zh} role="radio" aria-checked={display.parts === mode}
                    onClick={() => setDisplay({ ...display, parts: mode })} />)}
              </div>
              <IconButton icon="joints" en="Joints and constraints" zh="铰与约束" aria-pressed={display.joints}
                onClick={() => setDisplay({ ...display, joints: !display.joints })} />
              <IconButton icon="forces" en="Force elements" zh="力元" aria-pressed={display.forces}
                onClick={() => setDisplay({ ...display, forces: !display.forces })} />
              <IconButton icon="frames" en="Frames" zh="坐标系" aria-pressed={display.frames}
                onClick={() => setDisplay({ ...display, frames: !display.frames })} />
              <IconButton icon="centerOfMass" en="Center of mass" zh="质心" aria-pressed={display.centerOfMass}
                onClick={() => setDisplay({ ...display, centerOfMass: !display.centerOfMass })} />
            </div>
          </div>
          {props.stale && (
            <div className="stale-badge" role="status">
              <span className="en">Stale preview</span>
              <span className="zh">预览已过期</span>
            </div>
          )}
          <div className="legend">
            {display.joints && <span>
              <i style={{ color: viewColors.joint }}><ToolbarIcon name="joints" /></i>
              Joints and constraints <span className="zh">铰与约束</span>
            </span>}
            {display.forces && <span>
              <i style={{ color: viewColors.forceElement }}><ToolbarIcon name="forces" /></i>
              Force elements <span className="zh">力元</span>
            </span>}
            <span>
              <i className="swatch selected" />
              Selected <span className="zh">选中</span>
            </span>
            <span className="legend-axes">
              <b className="axis-letter axis-x">x</b>
              <b className="axis-letter axis-y">y</b>
              <b className="axis-letter axis-z">z</b>
              Axes <span className="zh">坐标轴</span>
            </span>
            {preview.gridFrame && <span><BilingualTitleText title={preview.gridFrame.gridTitle} /></span>}
          </div>
        </>
      )}
      {viewFailure === null && vehicle !== null && preview === null && (
        <div className="view-notice no-drawing">
          Preview requires a successful model check. <span className="zh">模型检查通过后可预览。</span>
          {props.checkRefusals}
        </div>
      )}
      {viewFailure === null && preview !== null && !hasDrawing && drawingFailure === null && (
        <div className="view-notice">
          No objects to display. <span className="zh">没有可显示的对象。</span>
        </div>
      )}
      {viewFailure === null && drawingFailure !== null && (
        <div className="view-notice failure" role="alert">
          The project cannot be drawn: {drawingFailure} <span className="zh">无法绘制该工程</span>
        </div>
      )}
      {props.children}
    </main>
  );
}
