import * as THREE from 'three';

import { elementKey, sameElement, type ElementReference, type MatrixRows, type Preview, type Vector3 } from '../service/vehicle_modeling_service_protocol.ts';
import type { VisualGeometry, VisualPart, WheelSectionSizes } from '../service/vehicle_modeling_service_protocol.ts';
import { frameAxisLengthMeters, frameMarker, markScaleForView, minimumMarkRadiusPixels } from './frame_marker_drawing.ts';
import { buildWheelSection, standardWheelSectionSizes, type WheelSection } from './schematic_wheel_section_geometry.ts';
import { viewColors, type ModelPalette } from './vehicle_model_view_colors_and_materials.ts';
import { axesLines, cylinderBetween, roundedBoxOutline, solidPartMesh } from './visual_definition_part_meshes.ts';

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
// Marks keep a schematic size in metres but are never drawn smaller than a
// few pixels, so that they can be seen and picked in a whole-vehicle view; a
// selected mark is drawn larger and over everything. A selected frame's axes
// are drawn over everything too, and never shorter on screen than can be read,
// so that its orientation shows at any distance and inside a part.

export type PartsDisplay = 'solid' | 'xray' | 'hidden';

export interface SceneDisplay {
  parts: PartsDisplay;
  frames: boolean;
  centerOfMass: boolean;
}

export const defaultSceneDisplay: SceneDisplay = { parts: 'solid', frames: false, centerOfMass: false };

/** Schematic sizes of the marks, in metres. */
const markSizes = {
  forceBarRadius: 0.014,
  forcePointRadius: 0.045,
  revoluteHalfLength: 0.2,
  revoluteRadius: 0.018,
  ballRadius: 0.05,
  weldHalfEdge: 0.04,
};

/** The least radius a selected mark is drawn with, in pixels. */
const selectedMarkRadiusPixels = 7;

/** The least length a selected frame's axes are drawn with, in pixels. */
const selectedFrameAxisPixels = 64;

/** A click counts on a mark within this multiple of its drawn radius. */
const pickMargin = 1.6;

/** Which display switch a drawing follows: the parts switch, none, or the frames switch. */
type DrawingLayer = 'parts' | 'marks' | 'frames';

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

/** A small shape standing for a joint, force element or frame; a bar grows only in thickness. */
interface Mark {
  mesh: THREE.Mesh;
  /** An invisible, slightly larger copy of the shape that clicks have to hit. */
  proxy: THREE.Mesh;
  shape: 'point' | 'bar';
  radiusMeters: number;
  usual: THREE.Material;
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
interface PickTarget {
  element: ElementReference;
  /** A selected mark: drawn over everything, so it comes before whatever is in front of it. */
  overEverything: boolean;
  /** A part drawn see-through while the parts are not shown solid: the ray goes on to what is drawn behind it. */
  letsRayThrough: boolean;
  /** Where an axis projects onto its own dot, keep the ordinary centre hit. */
  centreProxy?: THREE.Mesh;
}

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

function mark(mesh: THREE.Mesh, shape: Mark['shape'], radiusMeters: number, usual: THREE.Material): Mark {
  const pickRadius = pickMargin * radiusMeters;
  const geometry =
    shape === 'point'
      ? new THREE.SphereGeometry(pickRadius, 10, 8)
      : new THREE.CylinderGeometry(pickRadius, pickRadius, (mesh.geometry as THREE.CylinderGeometry).parameters.height, 10);
  const proxy = new THREE.Mesh(geometry);
  proxy.visible = false;
  proxy.position.copy(mesh.position);
  proxy.quaternion.copy(mesh.quaternion);
  return { mesh, proxy, shape, radiusMeters, usual };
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
    this.drawFrames(preview);
    this.drawJoints(preview);
    this.drawForceElements(preview);
    this.root.updateMatrixWorld(true);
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
      const drawing: Drawing = {
        element: frame.element,
        layer: 'frames',
        parts: [],
        marks: [mark(dot, 'point', dot.geometry.parameters.radius, dot.material)],
        companions: [axes],
      };
      this.add(drawing, group);
      this.frameAxes.set(drawing, axes);
    }
  }

  private addMark(element: ElementReference, drawn: Mark): void {
    this.add({ element, layer: 'marks', parts: [], marks: [drawn], companions: [] }, this.vehicle);
  }

  private drawJoints(preview: Preview): void {
    const joint = this.palette.joint;
    for (const revolute of preview.revoluteJoints) {
      const location = new THREE.Vector3(...revolute.locationInDrawingFrameMeters);
      const half = new THREE.Vector3(...revolute.axisInDrawingFrame).multiplyScalar(markSizes.revoluteHalfLength);
      const axis = cylinderBetween(location.clone().sub(half), location.clone().add(half), markSizes.revoluteRadius, joint);
      this.addMark(revolute.element, mark(axis, 'bar', markSizes.revoluteRadius, joint));
    }
    for (const ball of preview.ballRpyJoints) {
      const sphere = new THREE.Mesh(new THREE.SphereGeometry(markSizes.ballRadius, 16, 12), joint);
      sphere.position.set(...ball.locationInDrawingFrameMeters);
      this.addMark(ball.element, mark(sphere, 'point', markSizes.ballRadius, joint));
    }
    for (const weld of preview.weldJoints) {
      const edge = 2 * markSizes.weldHalfEdge;
      const cube = new THREE.Mesh(new THREE.BoxGeometry(edge, edge, edge), joint);
      cube.position.set(...weld.locationInDrawingFrameMeters);
      this.addMark(weld.element, mark(cube, 'point', markSizes.weldHalfEdge, joint));
    }
  }

  private drawForceElements(preview: Preview): void {
    const force = this.palette.forceElement;
    for (const drawing of preview.forceElements) {
      const reference = new THREE.Vector3(...drawing.referenceEndInDrawingFrameMeters);
      const opposite = new THREE.Vector3(...drawing.oppositeEndInDrawingFrameMeters);
      // Ends closer than a point mark is wide would draw a bar hidden inside it: draw the point.
      if (reference.distanceTo(opposite) < 2 * markSizes.forcePointRadius) {
        const point = new THREE.Mesh(new THREE.OctahedronGeometry(markSizes.forcePointRadius), force);
        point.position.copy(reference).add(opposite).multiplyScalar(0.5);
        this.addMark(drawing.element, mark(point, 'point', markSizes.forcePointRadius, force));
      } else {
        const bar = cylinderBetween(reference, opposite, markSizes.forceBarRadius, force);
        this.addMark(drawing.element, mark(bar, 'bar', markSizes.forceBarRadius, force));
      }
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
    if (drawing.layer === 'frames') return this.display.frames;
    return true;
  }

  /**
   * The drawing a ray points at. Only what is drawn now can be picked. The ray meets the nearest drawn shape, and a
   * selected mark first, since it is drawn over everything. While the parts are shown as x-ray or hidden, a part
   * drawn see-through lets the ray on to what is drawn behind it, and is picked only where nothing is.
   */
  pick(raycaster: THREE.Raycaster): ElementReference | null {
    const objects = new Set(raycaster.intersectObjects([...this.pickTargets.keys()], false).map((hit) => hit.object));
    const hits = [...objects].map((object) => this.pickTargets.get(object)!)
      .filter((hit) => !hit.centreProxy || !objects.has(hit.centreProxy));
    const picked = hits.find((hit) => hit.overEverything) ?? hits.find((hit) => !hit.letsRayThrough) ?? hits[0];
    return picked?.element ?? null;
  }

  /** Grows every mark, and a selected frame's axes, to its least size on screen for this camera; call before rendering. */
  fitMarksToScreen(camera: THREE.PerspectiveCamera, heightPixels: number): void {
    const scale = markScaleForView(camera, heightPixels);
    for (const [drawing, axes] of this.frameAxes) {
      const selected = sameElement(drawing.element, this.highlighted);
      axes.scale.setScalar(selected ? scale(axes, frameAxisLengthMeters, selectedFrameAxisPixels) : 1);
    }
    for (const drawing of this.drawings) {
      const pixels = sameElement(drawing.element, this.highlighted) ? selectedMarkRadiusPixels : minimumMarkRadiusPixels;
      for (const each of drawing.marks) {
        const factor = scale(each.mesh, each.radiusMeters, pixels);
        for (const object of [each.mesh, each.proxy]) {
          if (each.shape === 'point') object.scale.setScalar(factor);
          else object.scale.set(factor, 1, factor);
        }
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
          this.pickTargets.set(part.mesh, { element, overEverything: false, letsRayThrough: seeThrough && !partsSolid });
        }
      }
      for (const each of drawing.marks) {
        each.mesh.visible = visible;
        each.mesh.material = selected ? palette.selectedMark : each.usual;
        // A selected mark is drawn last, over everything.
        each.mesh.renderOrder = selected ? 10 : 0;
        if (visible) this.pickTargets.set(each.proxy, { element: drawing.element, overEverything: selected, letsRayThrough: false });
      }
      for (const companion of drawing.companions) companion.visible = visible;
      const axes = this.frameAxes.get(drawing);
      if (axes !== undefined) {
        axes.material = selected ? palette.selectedFrameAxes : palette.frameAxes;
        axes.renderOrder = selected ? 10 : 0;
        if (visible) this.pickTargets.set(axes, {
          element: drawing.element, overEverything: selected, letsRayThrough: false, centreProxy: drawing.marks[0]!.proxy,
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
    const bounds = new THREE.Box3().setFromObject(this.vehicle);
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
