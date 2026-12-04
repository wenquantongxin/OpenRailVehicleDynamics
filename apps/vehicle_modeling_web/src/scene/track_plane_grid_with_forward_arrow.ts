import * as THREE from 'three';

import type { Preview } from '../service/vehicle_modeling_service_protocol.ts';
import { drawingPoseMatrix } from './vehicle_preview_scene.ts';
import { framedBox } from './vehicle_model_view_camera_presets.ts';
import { viewColors } from './vehicle_model_view_colors_and_materials.ts';

// A drafting grid in the frame at the vehicle layout zero, one line per
// metre and a stronger one every five, a little larger than the drawn vehicle,
// with an arrow beside the vehicle's front end pointing forward, to +x, on the
// side the overview looks from. Beside a drawing shorter than a vehicle the
// arrow and its label shrink with the length the camera frames, so that they
// never take more than about a third of it. Built in the drawing frame under
// a group turned like the preview's root.

function gridLines(positions: number[], color: string): THREE.LineSegments {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  return new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color }));
}

function forwardLabel(scale: number): THREE.Sprite {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const context = canvas.getContext('2d');
  if (context === null) {
    throw new Error('2D canvas is not available');
  }
  context.fillStyle = viewColors.direction;
  context.font = '600 40px -apple-system, "Segoe UI", "Ubuntu Sans", Ubuntu, Arial, sans-serif';
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText('+x', 64, 34);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const label = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthWrite: false }));
  label.scale.set(0.8 * scale, 0.4 * scale, 1);
  return label;
}

/** The arrow's length beside a vehicle, or any drawing framed at least the length below; beside a shorter one it shrinks in proportion. */
const forwardArrowLengthMeters = 2.4;
const framedLengthForFullArrowMeters = 7.5;

/**
 * Where the forward arrow lies beside a drawing that fills the given box of three's world, and how large it is drawn:
 * its tip along x and the line across it lies on, in the drawing frame, and its scale, 1 beside a vehicle.
 */
export function forwardArrowPlacement(bounds: THREE.Box3): { tip: number; side: number; scale: number; lengthMeters: number } {
  const framed = framedBox(bounds);
  const scale = Math.min(1, (framed.max.x - framed.min.x) / framedLengthForFullArrowMeters);
  return { tip: bounds.max.x - 0.5 * scale, side: bounds.min.z - 1 * scale, scale, lengthMeters: forwardArrowLengthMeters * scale };
}

/** Takes a y-up grid at the origin into the layout frame, in three's y-up world. */
export function gridFrameTransform(layout: Preview['pathFrames'][number] | null): THREE.Matrix4 {
  if (layout === null) return new THREE.Matrix4();
  const yUp = new THREE.Matrix4().makeRotationX(Math.PI / 2);
  return yUp.clone().multiply(drawingPoseMatrix(layout.rotation, layout.origin)).multiply(yUp.invert());
}

export function buildGroundGrid(worldBounds: THREE.Box3, layout: Preview['layoutFrame']): THREE.Group {
  const transform = gridFrameTransform(layout);
  const bounds = worldBounds.clone().applyMatrix4(transform.clone().invert());
  const group = new THREE.Group();
  group.rotation.x = Math.PI / 2;
  // In the grid's y-up box, x is longitudinal and z is lateral.
  const x0 = Math.floor(bounds.min.x) - 3;
  const x1 = Math.ceil(bounds.max.x) + 3;
  const y0 = Math.floor(bounds.min.z) - 2;
  const y1 = Math.ceil(bounds.max.z) + 2;
  const minor: number[] = [];
  const major: number[] = [];
  for (let x = x0; x <= x1; ++x) (x % 5 === 0 ? major : minor).push(x, y0, 0, x, y1, 0);
  for (let y = y0; y <= y1; ++y) (y % 5 === 0 ? major : minor).push(x0, y, 0, x1, y, 0);
  group.add(gridLines(minor, viewColors.gridMinor), gridLines(major, viewColors.gridMajor));

  // The arrow lies 2 mm above the plane so that it never fights the lines.
  const { tip, side, scale, lengthMeters } = forwardArrowPlacement(bounds);
  const arrowShape = new THREE.Shape()
    .moveTo(tip - lengthMeters, side - 0.05 * scale)
    .lineTo(tip - 0.6 * scale, side - 0.05 * scale)
    .lineTo(tip - 0.6 * scale, side - 0.2 * scale)
    .lineTo(tip, side)
    .lineTo(tip - 0.6 * scale, side + 0.2 * scale)
    .lineTo(tip - 0.6 * scale, side + 0.05 * scale)
    .lineTo(tip - lengthMeters, side + 0.05 * scale)
    .closePath();
  const arrow = new THREE.Mesh(new THREE.ShapeGeometry(arrowShape), new THREE.MeshBasicMaterial({ color: viewColors.direction, side: THREE.DoubleSide }));
  arrow.position.z = -0.002;
  const label = forwardLabel(scale);
  label.position.set(tip + 0.5 * scale, side, -0.25 * scale);
  group.add(arrow, label);
  group.applyMatrix4(transform);
  return group;
}

export function disposeGroundGrid(group: THREE.Group): void {
  group.traverse((object) => {
    if (object instanceof THREE.LineSegments || object instanceof THREE.Mesh) {
      object.geometry.dispose();
      (object.material as THREE.Material).dispose();
    }
    if (object instanceof THREE.Sprite) {
      object.material.map?.dispose();
      object.material.dispose();
    }
  });
}
