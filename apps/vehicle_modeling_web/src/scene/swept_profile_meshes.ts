import * as THREE from 'three';
import { drawingPoseMatrix } from './vehicle_preview_scene.ts';
import type { Preview, Vector3 } from '../service/vehicle_modeling_service_protocol.ts';
import type { ModelPalette } from './vehicle_model_view_colors_and_materials.ts';

type Path = Pick<Preview, 'pathFrames' | 'sweptSections' | 'pathExtensionLengths' | 'sectionFrames'>;
type Frame = Path['pathFrames'][number];

function sameNumbers(a: readonly number[], b: readonly number[]): boolean {
  return a.length === b.length && a.every((n, i) => n === b[i]);
}

function sameRotation(a: Frame, b: Frame): boolean {
  return a.rotation.every((row, i) => sameNumbers(row, b.rotation[i]!));
}

const stripLengthMeters = 128;

/** Split long chords before conversion to Float32. The intermediate axes linearly
 * interpolate the two displayed cross sections. */
function localFrames(path: readonly Frame[]): Frame[] {
  const frames: Frame[] = [path[0]!];
  const interpolate = (a: Vector3, b: Vector3, t: number): Vector3 =>
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])];
  for (let i = 1; i < path.length; ++i) {
    const a = path[i - 1]!, b = path[i]!;
    const distance = new THREE.Vector3(...a.origin).distanceTo(new THREE.Vector3(...b.origin));
    const count = Math.ceil(distance / stripLengthMeters);
    for (let j = 1; j < count; ++j) {
      const t = j / count;
      frames.push({ origin: interpolate(a.origin, b.origin, t), rotation: [
        interpolate(a.rotation[0], b.rotation[0], t), interpolate(a.rotation[1], b.rotation[1], t),
        interpolate(a.rotation[2], b.rotation[2], t),
      ] });
    }
    frames.push(b);
  }
  return frames;
}

function sameFrames(a: Frame[], b: Frame[]): boolean {
  return a.length === b.length && a.every((frame, i) =>
    sameNumbers(frame.origin, b[i]!.origin) && sameRotation(frame, b[i]!));
}

function samePath(a: Path, b: Path): boolean {
  return sameFrames(a.pathFrames, b.pathFrames) && a.sweptSections.length === b.sweptSections.length &&
    a.sectionFrames.length === b.sectionFrames.length && a.sectionFrames.every((frames, i) => sameFrames(frames, b.sectionFrames[i]!)) &&
    a.sweptSections.every((section, i) => {
      const next = b.sweptSections[i]!;
      return section.length === next.length && section.every((point, j) => sameNumbers(point, next[j]!));
    });
}

/** In a straight stretch, sweeping between its ends gives exactly the same surface. */
function changesSweep(before: Frame, frame: Frame, after: Frame): boolean {
  if (!sameRotation(before, frame) || !sameRotation(frame, after)) return true;
  const incoming = new THREE.Vector3(...frame.origin).sub(new THREE.Vector3(...before.origin));
  const outgoing = new THREE.Vector3(...after.origin).sub(new THREE.Vector3(...frame.origin));
  return incoming.dot(outgoing) < 0 || incoming.cross(outgoing).lengthSq() !== 0;
}

function surface(frames: Frame[], localOrigin: THREE.Vector3, section: [number, number][], material: THREE.Material): THREE.Mesh {
  const width = section.length;
  const vertices = frames.length * width;
  const positions = new Float32Array(vertices * 3);
  const Index = vertices <= 65535 ? Uint16Array : Uint32Array;
  const indices = new Index(6 * (frames.length - 1) * (width - 1));
  for (const [s, { origin, rotation }] of frames.entries()) {
    const start = new THREE.Vector3(...origin).sub(localOrigin);
    for (const [j, [y, z]] of section.entries()) {
      const index = s * width + j;
      for (let axis = 0; axis < 3; ++axis) {
        const row = rotation[axis]!;
        positions[3 * index + axis] = start.getComponent(axis) + row[1] * y + row[2] * z;
      }
      if (s + 1 < frames.length && j + 1 < width) {
        const k = 6 * (s * (width - 1) + j);
        indices[k] = index;
        indices[k + 1] = indices[k + 4] = index + width;
        indices[k + 2] = indices[k + 3] = index + 1;
        indices[k + 5] = index + width + 1;
      }
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  return new THREE.Mesh(geometry, material);
}

function pathStrip(frames: Frame[], sections: Path['sweptSections'], centerline: boolean, palette: ModelPalette): THREE.Group {
  const strip = new THREE.Group();
  strip.position.fromArray(frames[0]!.origin);
  if (centerline) {
    const points = frames.map((frame) => new THREE.Vector3(...frame.origin).sub(strip.position));
    strip.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), palette.trackCenterline));
  }
  for (const section of sections) strip.add(surface(frames, strip.position, section, palette.sweptSurface));
  return strip;
}

const unitFrame: Frame = { origin: [0, 0, 0], rotation: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] };

/** Keep GPU geometry between vehicle edits. Each strip has its own double-precision origin. */
export class SweptPathDrawing {
  readonly root = new THREE.Group();
  private path: Path | null = null;
  private ends: THREE.Group[] = [];
  private readonly palette: ModelPalette;

  constructor(palette: ModelPalette) {
    this.palette = palette;
  }

  update(path: Path | null): void {
    if (path === this.path) return;
    if (!path || !this.path || !samePath(path, this.path)) {
      this.root.traverse((object) => {
        if (object instanceof THREE.Line || object instanceof THREE.Mesh) object.geometry.dispose();
      });
      this.root.clear();
      this.ends = [];
      if (path?.pathFrames.length) this.build(path);
    }
    this.path = path;
    if (path) this.ends.forEach((end, i) => {
      end.scale.x = path.pathExtensionLengths[i]!;
      end.visible = end.scale.x > 0;
    });
  }

  private addStrips(path: Frame[], sections: Path['sweptSections'], centerline: boolean): void {
    const frames = localFrames(path);
    for (let start = 0; start + 1 < frames.length;) {
      const origin = new THREE.Vector3(...frames[start]!.origin);
      let end = start + 1;
      while (end + 1 < frames.length && end - start < 16 &&
        origin.distanceTo(new THREE.Vector3(...frames[end + 1]!.origin)) <= stripLengthMeters) ++end;
      const retained = frames.slice(start, end + 1).filter((frame, i, span) =>
        i === 0 || i === span.length - 1 || changesSweep(span[i - 1]!, frame, span[i + 1]!));
      this.root.add(pathStrip(retained, sections, centerline, this.palette));
      start = end;
    }
  }

  private build(path: Path): void {
    const sections = path.sectionFrames.length ? [] : path.sweptSections;
    this.addStrips(path.pathFrames, sections, true);
    path.sectionFrames.forEach((frames, i) => this.addStrips(frames, [path.sweptSections[i]!], false));
    const frames = path.pathFrames;
    // Tangent extensions vary only in length, even when a body moves beyond the line.
    this.ends = [frames[0]!, frames[frames.length - 1]!].map((frame, i) => {
      const end = pathStrip([unitFrame, { ...unitFrame, origin: [i === 0 ? -1 : 1, 0, 0] }], sections, true, this.palette);
      end.applyMatrix4(drawingPoseMatrix(frame.rotation, frame.origin));
      this.root.add(end);
      return end;
    });
  }
}
