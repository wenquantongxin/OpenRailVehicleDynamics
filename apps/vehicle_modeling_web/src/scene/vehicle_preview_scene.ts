import * as THREE from 'three';

import { elementKey, sameElement, type ElementReference, type MatrixRows, type Preview, type Vector3 } from '../service/vehicle_modeling_service_protocol.ts';
import type { VisualGeometry, VisualPart, WheelSectionSizes } from '../service/vehicle_modeling_service_protocol.ts';
import { frameAxisLengthMeters, frameMarker, markScaleForView, minimumMarkRadiusPixels } from './frame_marker_drawing.ts';
import { ball, hinge, linkMarks, markOrder, showMark, symbolPitch, weld, type Mark } from './mechanism_marks.ts';
import { buildWheelSection, standardWheelSectionSizes, type WheelSection } from './schematic_wheel_section_geometry.ts';
import { viewColors, type ModelPalette } from './vehicle_model_view_colors_and_materials.ts';
import { axesLines, roundedBoxOutline, solidPartMesh } from './visual_definition_part_meshes.ts';

// The three.js drawing of one preview. Everything is built in the drawing
// frame (+x forward, +y right, +z down, metres) under a root group turned the
// way the scene viewer turns its root: a quarter turn about x maps (x, y, z) of
// the drawing frame to (x, -z, y) of three's y-up world, so nothing else
// permutes axes. A rigid body is a group at its pose holding its visual
// definition parts in its own frame. A wheel is a part of the body it turns
// with, standing at its datum: a rigid wheelset's axle and both its wheels are
// one drawing, each independently rotating wheel its own; selecting a wheel's
// contact interface highlights that wheel alone. Joints and force elements are marks
// at their drawn places; fixed frames are small triads, shown on request.
// Every drawing shows the element the preview names for it.
//
// Mechanism symbols keep their anchor points and a bounded size on screen.
// Only the links between anchors show which segments pass behind parts.
// The selected fixed frame's axes stay legible at any distance.

export type PartsDisplay = 'solid' | 'xray' | 'hidden';

export interface SceneDisplay {
  parts: PartsDisplay;
  joints: boolean;
  forces: boolean;
  frames: boolean;
  centerOfMass: boolean;
}

export const defaultSceneDisplay: SceneDisplay = {
  parts: 'solid', joints: true, forces: true, frames: false, centerOfMass: false,
};

/** The least radius a selected frame dot is drawn with, in pixels. */
const selectedFrameRadiusPixels = 7;

/** The least length a selected frame's axes are drawn with, in pixels. */
const selectedFrameAxisPixels = 64;

type DrawingLayer = 'parts' | 'joints' | 'forces' | 'frames';

interface PartMesh {
  mesh: THREE.Mesh;
  usual: THREE.Material;
  xray: THREE.Material;
  outline?: { lines: THREE.LineSegments; color?: string };
  /** A solid's project element or a wheel's contact interface, used for highlighting. */
  ownElement: ElementReference;
  /** Only project solids are selected by clicking inside an already selected body. */
  selectablePart: boolean;
}

export interface Drawing {
  element: ElementReference;
  layer: DrawingLayer;
  parts: PartMesh[];
  marks: Mark[];
  /** Further objects shown and hidden with the drawing: a frame's axis lines, a shell's outline. */
  companions: THREE.Object3D[];
}

interface BodyDrawing extends Drawing {
  centerOfMass: Vector3;
}

/** A shape drawn now, which a ray can therefore pick, and how it meets the ray. */
type PickTarget = { element: ElementReference } & (
  | { part: 'solid' | 'see-through' }
  | { mark: Mark }
  | { centreProxy: THREE.Object3D }
);

export function drawingPoseMatrix(rotation: MatrixRows, origin: Vector3): THREE.Matrix4 {
  const [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]] = rotation;
  return new THREE.Matrix4().set(r00, r01, r02, origin[0], r10, r11, r12, origin[1], r20, r21, r22, origin[2], 0, 0, 0, 1);
}

function posedGroup(rotation: MatrixRows, origin: Vector3): THREE.Group {
  const group = new THREE.Group();
  group.applyMatrix4(drawingPoseMatrix(rotation, origin));
  return group;
}

/** A screen-facing quartered ring for the selected body's center of mass. */
function centerOfMassMarker() {
  const side = 32;
  const pixels = new Uint8Array(side * side * 4);
  for (let y = 0; y < side; ++y) {
    for (let x = 0; x < side; ++x) {
      const dx = x + 0.5 - side / 2;
      const dy = y + 0.5 - side / 2;
      const radius = Math.hypot(dx, dy);
      if (radius < side / 8 || radius > side / 2) continue;
      pixels.set(dx * dy > 0 ? [255, 216, 0, 255] : [24, 24, 24, 255], (y * side + x) * 4);
    }
  }
  const texture = new THREE.DataTexture(pixels, side, side);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.minFilter = texture.magFilter = THREE.LinearFilter;
  texture.needsUpdate = true;
  const geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0], 3));
  geometry.boundingBox = new THREE.Box3(); // A screen annotation contributes nothing to the framing bounds.
  const marker = new THREE.Points(geometry, new THREE.PointsMaterial({
    map: texture, size: 16, sizeAttenuation: false, toneMapped: false,
    transparent: true, depthWrite: false, depthTest: false,
  }));
  marker.name = 'center-of-mass';
  marker.renderOrder = 11;
  return marker;
}

/** Groups parts by their current owner and reports those whose body has no drawing. */
export function assignPartsToDrawnBodies(visualGeometry: VisualGeometry | null, preview: Preview): { byBody: Map<string, VisualPart[]>; withoutBody: VisualPart[] } {
  const byBody = new Map<string, VisualPart[]>(preview.rigidBodies.map((body) => [elementKey(body.element), []]));
  const withoutBody: VisualPart[] = [];
  for (const part of visualGeometry?.parts ?? []) {
    const parts = byBody.get(elementKey(part.body));
    if (parts === undefined) withoutBody.push(part);
    else parts.push(part);
  }
  return { byBody, withoutBody };
}

export class VehiclePreviewScene {
  /** Holds everything, turned from the drawing frame into three's world. */
  readonly root = new THREE.Group();
  private readonly vehicle = new THREE.Group();
  private readonly framing = new THREE.Box3();
  readonly drawings: Drawing[] = [];
  /** Pickable part meshes, mark proxies and the visible marker axes. */
  private readonly pickTargets = new Map<THREE.Object3D, PickTarget>();
  private readonly bodyDrawings = new Map<string, BodyDrawing>();
  private readonly centerOfMass = centerOfMassMarker();
  /** The visual definition's own axes parts, shown with the frames. */
  private readonly bodyAxes: { lines: THREE.LineSegments; element: ElementReference }[] = [];
  /** Each fixed frame's axis lines, by its drawing. */
  private readonly frameAxes = new Map<Drawing, THREE.LineSegments>();
  private readonly palette: ModelPalette;
  private display = defaultSceneDisplay;
  private highlighted: ElementReference | null = null;

  constructor(preview: Preview, visualGeometry: VisualGeometry | null, palette: ModelPalette) {
    this.palette = palette;
    this.root.rotation.x = Math.PI / 2;
    this.root.add(this.vehicle, this.centerOfMass);
    this.drawBodies(preview, assignPartsToDrawnBodies(visualGeometry, preview).byBody);
    this.drawWheels(preview, visualGeometry?.wheelSections);
    // Only solids and anchor positions set the view, never the size of a symbol or pick proxy.
    this.root.updateMatrixWorld(true);
    this.framing.setFromObject(this.vehicle);
    this.drawFrames(preview);
    this.drawMechanism(preview);
    this.root.updateMatrixWorld(true);
    for (const { marks } of this.drawings) {
      for (const { mesh } of marks) this.framing.expandByPoint(mesh.getWorldPosition(new THREE.Vector3()));
    }
    this.refresh();
  }

  /** Adds a drawing's objects under the parent. */
  private add(drawing: Drawing, parent: THREE.Object3D): void {
    for (const part of drawing.parts) parent.add(part.mesh);
    for (const { mesh, proxy } of drawing.marks) parent.add(mesh, proxy);
    for (const companion of drawing.companions) parent.add(companion);
    this.drawings.push(drawing);
  }

  private drawBodies(preview: Preview, partsByBody: Map<string, VisualPart[]>): void {
    for (const body of preview.rigidBodies) {
      const group = posedGroup(body.rotationDrawingFromLocal, body.originInDrawingFrameMeters);
      this.vehicle.add(group);
      const drawing: BodyDrawing = {
        element: body.element, layer: 'parts', parts: [], marks: [], companions: [],
        centerOfMass: body.centerOfMassInDrawingFrameMeters,
      };
      for (const part of partsByBody.get(elementKey(body.element))!) {
        if (part.kind === 'axes') {
          const axes = axesLines(part.lengthMeters, [viewColors.axisX, viewColors.axisY, viewColors.axisZ], this.palette.frameAxes);
          axes.position.set(...part.originInBodyFrameMeters);
          group.add(axes);
          this.bodyAxes.push({ lines: axes, element: part.element });
          continue;
        }
        const usual = this.palette.partMaterial(part);
        const mesh = solidPartMesh(part, usual);
        const drawn: PartMesh = { mesh, usual, xray: this.palette.partMaterial(part, true), ownElement: part.element, selectablePart: true };
        if (part.kind === 'box' && part.appearance === 'shell') {
          const outline = new THREE.LineSegments(roundedBoxOutline(part.sizeMeters, part.cornerRadiusMeters), this.palette.shellOutline(part.color));
          outline.position.set(...part.centerInBodyFrameMeters);
          outline.renderOrder = 4;
          drawing.companions.push(outline);
          drawn.outline = { lines: outline, color: part.color };
        }
        drawing.parts.push(drawn);
      }
      this.add(drawing, group);
      this.bodyDrawings.set(elementKey(body.element), drawing);
    }
  }

  /** Each wheel turned about its outward spin axis, the lathe's +y, at its datum in the drawing frame. */
  private drawWheels(preview: Preview, sizesByInterface?: ReadonlyMap<string, WheelSectionSizes>): void {
    const geometries = new Map<WheelSectionSizes, Map<number, WheelSection>>();
    for (const wheel of preview.wheels) {
      const body = this.bodyDrawings.get(elementKey(wheel.wheelBody));
      if (body === undefined) {
        throw new Error(`the preview draws a wheel of '${wheel.element.name}' on '${wheel.wheelBody.name}', which it does not draw`);
      }
      const radius = wheel.nominalRollingRadiusMeters;
      const sizes = sizesByInterface?.get(wheel.element.name) ?? standardWheelSectionSizes;
      let sections = geometries.get(sizes);
      if (!sections) {
        sections = new Map();
        geometries.set(sizes, sections);
      }
      let section = sections.get(radius);
      if (section === undefined) {
        section = buildWheelSection(radius, sizes);
        sections.set(radius, section);
      }
      const group = new THREE.Group();
      group.position.set(...wheel.datumInDrawingFrameMeters);
      group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...wheel.outwardSpinAxisInDrawingFrame));
      this.vehicle.add(group);
      for (const [geometry, usual] of [
        [section.body, this.palette.wheelBody],
        [section.tread, this.palette.wheelTread],
      ] as const) {
        const mesh = new THREE.Mesh(geometry, usual);
        group.add(mesh);
        body.parts.push({ mesh, usual, xray: this.palette.ghost, ownElement: wheel.element, selectablePart: false });
      }
    }
  }

  private drawFrames(preview: Preview): void {
    for (const frame of preview.fixedFrames) {
      const group = posedGroup(frame.rotationDrawingFromLocal, frame.originInDrawingFrameMeters);
      this.vehicle.add(group);
      const { dot, axes } = frameMarker(this.palette);
      const proxy = new THREE.Mesh(new THREE.SphereGeometry(1.6 * dot.geometry.parameters.radius, 10, 8), dot.material);
      proxy.visible = false;
      const drawing: Drawing = {
        element: frame.element,
        layer: 'frames',
        parts: [],
        marks: [{ shape: 'frame', mesh: dot, proxy, usual: dot.material }],
        companions: [axes],
      };
      this.add(drawing, group);
      this.frameAxes.set(drawing, axes);
    }
  }

  private drawMechanism(preview: Preview): void {
    const draw = (element: ElementReference, marks: Mark[], layer: DrawingLayer = 'joints') =>
      this.add({ element, layer, parts: [], marks, companions: [] }, this.vehicle);
    for (const joint of preview.revoluteJoints) {
      draw(joint.element, [hinge(new THREE.Vector3(...joint.locationInDrawingFrameMeters),
        new THREE.Vector3(...joint.axisInDrawingFrame), this.palette)]);
    }
    for (const joint of preview.ballRpyJoints) {
      draw(joint.element, [ball(new THREE.Vector3(...joint.locationInDrawingFrameMeters), this.palette)]);
    }
    for (const joint of preview.weldJoints) {
      draw(joint.element, [weld(new THREE.Vector3(...joint.locationInDrawingFrameMeters), this.palette)]);
    }
    for (const link of preview.forceElements) {
      const start = new THREE.Vector3(...link.referenceEndInDrawingFrameMeters);
      const end = new THREE.Vector3(...link.oppositeEndInDrawingFrameMeters);
      draw(link.element, linkMarks(start, end, link.isConstraint, this.palette), link.isConstraint ? 'joints' : 'forces');
    }
  }

  setDisplay(display: SceneDisplay): void {
    this.display = display;
    this.refresh();
  }

  setHighlight(element: ElementReference | null): void {
    this.highlighted = element;
    this.refresh();
  }

  /**
   * Whether the display switches show the drawing now; a selected drawing they always show. A part standing for a
   * selected element of its own, a wheel for its contact interface, is drawn even when its drawing is not shown.
   */
  shown(drawing: Drawing): boolean {
    if (sameElement(drawing.element, this.highlighted)) return true;
    if (drawing.layer === 'parts') return this.display.parts !== 'hidden';
    return this.display[drawing.layer];
  }

  /** Solid parts stop the ray. For exposed symbols pick the diamond at the
   * centre and the joint around it, independently of the selection highlight. */
  pick(raycaster: THREE.Raycaster): ElementReference | null {
    const hits = raycaster.intersectObjects([...this.pickTargets.keys()], false);
    const objects = new Set(hits.map(hit => hit.object));
    let solidDepth = Infinity;
    let part: ElementReference | null = null;
    for (const { object, distance } of hits) {
      const target = this.pickTargets.get(object)!;
      if (!('part' in target)) continue;
      if (target.part === 'solid') {
        solidDepth = distance;
        part = target.element;
        break;
      }
      part ??= target.element;
    }
    const toAnchor = new THREE.Vector3();
    const { origin, direction } = raycaster.ray;
    let picked: ElementReference | null = null;
    let priority = -1;
    let nearest = Infinity;
    for (const { object, distance } of hits) {
      const target = this.pickTargets.get(object)!;
      if ('part' in target || ('centreProxy' in target && objects.has(target.centreProxy))) continue;
      const mark = 'mark' in target ? target.mark : null;
      if ((!mark || mark.shape === 'frame') && sameElement(target.element, this.highlighted)) return target.element;
      let offset = distance;
      if (mark && mark.shape !== 'link' && mark.shape !== 'frame') {
        // Use the anchor depth, not the front of the pick proxy. For overlapping
        // symbols of one kind, prefer the centre nearest the pointer in angle.
        toAnchor.setFromMatrixPosition(mark.mesh.matrixWorld).sub(origin);
        const depth = direction.dot(toAnchor);
        if (depth <= 0 || depth > solidDepth) continue;
        offset = toAnchor.cross(direction).lengthSq() / (depth * depth);
      } else if (distance > solidDepth) continue;
      const rank = mark ? markOrder[mark.shape] : 0;
      if (rank > priority || (rank === priority && offset < nearest)) {
        picked = target.element;
        priority = rank;
        nearest = offset;
      }
    }
    return picked ?? part;
  }

  /** Perspective scale depends on camera-space depth, not distance from the centre of the view. */
  fitMarksToScreen(camera: THREE.PerspectiveCamera, heightPixels: number): void {
    const scale = markScaleForView(camera, heightPixels);
    for (const [drawing, axes] of this.frameAxes) {
      const selected = sameElement(drawing.element, this.highlighted);
      axes.scale.setScalar(selected ? scale(axes, frameAxisLengthMeters, selectedFrameAxisPixels) : 1);
    }
    camera.updateMatrixWorld();
    const facing = this.vehicle.getWorldQuaternion(new THREE.Quaternion()).invert().multiply(camera.quaternion);
    const viewPosition = new THREE.Vector3();
    const pixelPitch = 2 / (heightPixels * camera.projectionMatrix.elements[5]!);
    for (const drawing of this.drawings) {
      const selected = sameElement(drawing.element, this.highlighted);
      for (const { shape, mesh, proxy } of drawing.marks) {
        if (!mesh.visible || shape === 'link') continue;
        if (shape === 'frame') {
          mesh.scale.setScalar(scale(mesh, (mesh.geometry as THREE.SphereGeometry).parameters.radius,
            selected ? selectedFrameRadiusPixels : minimumMarkRadiusPixels));
        } else {
          const depth = -mesh.getWorldPosition(viewPosition).applyMatrix4(camera.matrixWorldInverse).z;
          const pitch = Math.max(camera.near, depth) * pixelPitch;
          mesh.scale.setScalar(THREE.MathUtils.clamp(symbolPitch, 0.8 * pitch, pitch) * (selected ? 1.4 : 1));
          if (shape !== 'hinge' && shape !== 'ball') mesh.quaternion.copy(facing);
        }
        proxy.scale.copy(mesh.scale);
        proxy.quaternion.copy(mesh.quaternion);
      }
    }
  }

  /** Draws every shape as the display and the highlight say, and makes exactly the drawn shapes pickable. */
  private refresh(): void {
    const palette = this.palette;
    const xray = this.display.parts === 'xray';
    const partsSolid = this.display.parts === 'solid';
    this.pickTargets.clear();
    const body = this.display.centerOfMass && this.highlighted ? this.bodyDrawings.get(elementKey(this.highlighted)) : undefined;
    this.centerOfMass.visible = body !== undefined;
    if (body) this.centerOfMass.position.set(...body.centerOfMass);
    for (const drawing of this.drawings) {
      const visible = this.shown(drawing);
      const selected = sameElement(drawing.element, this.highlighted);
      const picksParts = selected || drawing.parts.some((part) => part.selectablePart && sameElement(part.ownElement, this.highlighted));
      for (const part of drawing.parts) {
        const partSelected = selected || sameElement(part.ownElement, this.highlighted);
        const seeThrough = part.usual.transparent || xray;
        part.mesh.visible = visible || partSelected;
        if (partSelected) part.mesh.material = seeThrough ? palette.selectedTranslucentPart : palette.selectedPart;
        else part.mesh.material = xray ? part.xray : part.usual;
        if (part.outline) part.outline.lines.material = palette.shellOutline(partSelected ? undefined : part.outline.color);
        if (part.mesh.visible) {
          const element = picksParts && part.selectablePart ? part.ownElement : drawing.element;
          this.pickTargets.set(part.mesh, { element, part: seeThrough && !partsSolid ? 'see-through' : 'solid' });
        }
      }
      for (const mark of drawing.marks) {
        mark.mesh.visible = visible;
        if (!visible) continue;
        showMark(mark, selected, drawing.layer === 'joints', palette);
        this.pickTargets.set(mark.proxy, { element: drawing.element, mark });
      }
      for (const companion of drawing.companions) companion.visible = visible;
      const axes = this.frameAxes.get(drawing);
      if (axes !== undefined) {
        axes.material = selected ? palette.selectedFrameAxes : palette.frameAxes;
        axes.renderOrder = selected ? 10 : 0;
        if (visible) this.pickTargets.set(axes, {
          element: drawing.element, centreProxy: drawing.marks[0]!.proxy,
        });
      }
    }
    for (const { lines, element } of this.bodyAxes) {
      const selected = sameElement(element, this.highlighted);
      lines.visible = this.display.frames || selected;
      lines.material = selected ? palette.selectedFrameAxes : palette.frameAxes;
      lines.renderOrder = selected ? 10 : 0;
    }
  }

  /** Frame the vehicle at its station, or the line when it is the only geometry. */
  bounds(): THREE.Box3 | null {
    const bounds = this.framing.clone();
    if (bounds.isEmpty()) bounds.setFromObject(this.root);
    return bounds.isEmpty() ? null : bounds;
  }

  dispose(): void {
    this.centerOfMass.material.map!.dispose();
    this.centerOfMass.material.dispose();
    this.centerOfMass.geometry.dispose();
    this.vehicle.traverse((object) => {
      if (object instanceof THREE.Mesh || object instanceof THREE.Line) {
        (object.geometry as THREE.BufferGeometry).dispose();
      }
    });
  }
}
