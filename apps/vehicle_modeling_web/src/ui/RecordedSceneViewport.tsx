import { useEffect, useRef } from 'react';

import { VehicleModelViewport } from '../scene/vehicle_model_viewport.ts';
import type { RecordedScene, RecordedSceneFrame } from '../service/recorded_scene.ts';

export function RecordedSceneViewport({ scene, frame }: { scene: RecordedScene; frame: RecordedSceneFrame | null }) {
  const container = useRef<HTMLDivElement>(null);
  const viewport = useRef<VehicleModelViewport | null>(null);
  useEffect(() => () => {
    viewport.current?.dispose();
    viewport.current = null;
  }, [scene]);
  useEffect(() => {
    if (!frame) return;
    if (viewport.current) {
      viewport.current.showRecordedFrame(frame);
    } else {
      viewport.current = new VehicleModelViewport(container.current!);
      viewport.current.showRecording(scene, frame);
    }
  }, [scene, frame]);
  return <div ref={container} className="recorded-scene-viewport" aria-label="Recorded scene 记录场景" />;
}
