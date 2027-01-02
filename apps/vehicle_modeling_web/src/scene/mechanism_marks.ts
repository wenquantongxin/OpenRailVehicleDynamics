import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { ModelPalette } from './vehicle_model_view_colors_and_materials.ts';

export interface Mark {
  shape: 'frame' | 'hinge' | 'ball' | 'weld' | 'end' | 'diamond' | 'link';
  mesh: THREE.Mesh;
  proxy: THREE.Mesh | THREE.Line;
  usual: THREE.Material;
  rim?: THREE.Mesh;
  outline?: THREE.Mesh;
  behind?: LineSegments2;
}

/** Metres per symbol unit before the viewport limits its size on screen. */
export const symbolPitch = 0.005;

// Draw point symbols in CSS pixels. Only the hinge and ball have a spatial
// orientation. A second, slightly wider shape sets the picking tolerance.
function symbol(shape: Mark['shape'], location: THREE.Vector3, geometry: THREE.BufferGeometry,
                hitArea: THREE.BufferGeometry, material: THREE.Material): Mark {
  const mesh = new THREE.Mesh(geometry, material);
  const proxy = new THREE.Mesh(hitArea, material);
  proxy.visible = false;
  mesh.scale.setScalar(symbolPitch);
  proxy.scale.copy(mesh.scale);
  mesh.position.copy(location);
  proxy.position.copy(location);
  return { shape, mesh, proxy, usual: material };
}

export function hinge(location: THREE.Vector3, axis: THREE.Vector3, palette: ModelPalette): Mark {
  const shape = (width: number) => mergeGeometries([
    new THREE.TorusGeometry(9, width, 8, 36),
    new THREE.CylinderGeometry(width, width, 30, 10).rotateX(Math.PI / 2),
  ]);
  const mark = symbol('hinge', location, shape(1), shape(2.6), palette.joint);
  mark.mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  mark.proxy.quaternion.copy(mark.mesh.quaternion);
  return mark;
}

export function ball(location: THREE.Vector3, palette: ModelPalette): Mark {
  const ring = () => new THREE.TorusGeometry(8, 0.9, 8, 32);
  return symbol('ball', location, mergeGeometries([
    ring(), ring().rotateX(Math.PI / 2), ring().rotateY(Math.PI / 2),
  ]), new THREE.SphereGeometry(10, 12, 8), palette.joint);
}

export function weld(location: THREE.Vector3, palette: ModelPalette): Mark {
  return symbol('weld', location, new THREE.RingGeometry(3.2 * Math.SQRT2, 5 * Math.SQRT2, 4, 1, Math.PI / 4),
    new THREE.BoxGeometry(13, 13, 4), palette.joint);
}

function endpoint(point: THREE.Vector3, constraint: boolean, single: boolean, palette: ModelPalette): Mark {
  if (constraint) {
    return symbol('end', point, new THREE.RingGeometry(3, 5, 24), new THREE.CircleGeometry(6, 16), palette.joint);
  }
  const radius = single ? 4.5 : 3.5;
  const diamond = new THREE.CircleGeometry(radius, 4);
  const mark = symbol('diamond', point, diamond, new THREE.CircleGeometry(radius + 1.5, 4), palette.forceElement);
  mark.rim = new THREE.Mesh(new THREE.CircleGeometry(radius + 1.3, 4), palette.rim);
  mark.outline = new THREE.Mesh(diamond, palette.selectedMark);
  mark.outline.scale.setScalar((radius + 3.8) / radius);
  mark.mesh.add(mark.outline, mark.rim);
  return mark;
}

/** Only exactly coincident ends share a symbol. Keep the line relative to
 * its first end so that short links far from the origin retain their length. */
export function linkMarks(start: THREE.Vector3, end: THREE.Vector3, constraint: boolean, palette: ModelPalette): Mark[] {
  if (start.equals(end)) return [endpoint(start, constraint, true, palette)];
  const delta = end.clone().sub(start);
  const geometry = new LineSegmentsGeometry().setPositions([0, 0, 0, ...delta.toArray()]);
  const usual = constraint ? palette.constraintLine : palette.forceLine;
  const mesh = new LineSegments2(geometry, usual);
  const behind = new LineSegments2(geometry, constraint ? palette.hiddenConstraintLine : palette.hiddenForceLine);
  mesh.add(behind);
  mesh.position.copy(start);
  // Pick the segment with the same screen allowance as the frame axes.
  const proxy = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), delta]), usual);
  proxy.visible = false;
  proxy.position.copy(start);
  return [
    { shape: 'link', mesh, proxy, usual, behind },
    endpoint(start, constraint, false, palette), endpoint(end, constraint, false, palette),
  ];
}

// The lines pass under the symbols. A selected drawing comes last, including
// its endpoints when its line passes through another symbol.
export const markOrder = { frame: 0, link: 5, weld: 6, end: 7, hinge: 8, ball: 8, diamond: 11 };

export function showMark(mark: Mark, selected: boolean, constraint: boolean, palette: ModelPalette) {
  const { mesh, shape, behind, rim, outline } = mark;
  mesh.renderOrder = markOrder[shape] + (selected ? 12 : 0);
  mesh.material = selected ? (behind ? palette.selectedLine : palette.selectedMark) : mark.usual;
  if (behind) {
    behind.material = selected ? palette.hiddenSelectedLine : constraint ? palette.hiddenConstraintLine : palette.hiddenForceLine;
    behind.renderOrder = mesh.renderOrder;
  }
  if (rim && outline) {
    outline.visible = selected;
    outline.renderOrder = mesh.renderOrder - 2;
    rim.renderOrder = mesh.renderOrder - 1;
    rim.scale.setScalar(selected ? 1.15 : 1);
  }
}
