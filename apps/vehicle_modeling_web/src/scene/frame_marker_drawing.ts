import * as THREE from 'three';

import { viewColors, type ModelPalette } from './vehicle_model_view_colors_and_materials.ts';
import { axesLines } from './visual_definition_part_meshes.ts';

export const frameAxisLengthMeters = 0.25;
export const minimumMarkRadiusPixels = 3.5;

const worldPosition = new THREE.Vector3();

/** Scale a mark up to its minimum screen size at its distance from this camera. */
export function markScaleForView(camera: THREE.PerspectiveCamera, heightPixels: number) {
  const metersPerPixelPerMeter = 2 * Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) / heightPixels;
  return (object: THREE.Object3D, lengthMeters: number, pixels: number): number => {
    const distance = object.getWorldPosition(worldPosition).distanceTo(camera.position);
    return Math.max(1, pixels * distance * metersPerPixelPerMeter / lengthMeters);
  };
}

/** Geometry in the marker's own frame, shared by the editing view and playback. */
export function frameMarker(palette: ModelPalette) {
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.025, 12, 8), palette.frameDot);
  const axes = axesLines(frameAxisLengthMeters, [viewColors.axisX, viewColors.axisY, viewColors.axisZ], palette.frameAxes);
  return { dot, axes };
}
