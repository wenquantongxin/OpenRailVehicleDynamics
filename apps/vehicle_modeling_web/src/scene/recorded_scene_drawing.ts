import * as THREE from 'three';

import type { RecordedFramePose, RecordedPart, RecordedScene, RecordedSceneFrame, RecordedWheelSection } from '../service/recorded_scene.ts';
import type { MatrixRows } from '../service/vehicle_modeling_service_protocol.ts';
import { frameMarker, markScaleForView, minimumMarkRadiusPixels } from './frame_marker_drawing.ts';
import { buildWheelSection, standardWheelSectionSizes } from './schematic_wheel_section_geometry.ts';
import { SweptPathDrawing } from './swept_profile_meshes.ts';
import { viewColors, type ModelPalette } from './vehicle_model_view_colors_and_materials.ts';
import { axesLines, roundedBoxOutline, solidPartMesh, type SolidPart } from './visual_definition_part_meshes.ts';

function sectionFrame({ origin_meters: origin, rotation_wxyz: [w, x, y, z] }: RecordedFramePose) {
  const m = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(x, y, z, w)).elements;
  const rotation: MatrixRows = [[m[0], m[4], m[8]], [m[1], m[5], m[9]], [m[2], m[6], m[10]]];
  return { origin, rotation };
}

function solid(part: Exclude<RecordedPart, { shape: 'axes' }>): SolidPart {
  switch (part.shape) {
    case 'box': return { kind: 'box', sizeMeters: part.size_meters, centerInBodyFrameMeters: part.center_in_body_frame_meters,
      cornerRadiusMeters: part.corner_radius_meters ?? 0, appearance: part.appearance };
    case 'sphere': return { kind: 'sphere', centerInBodyFrameMeters: part.center_in_body_frame_meters,
      radiusMeters: part.radius_meters, appearance: part.appearance };
    case 'cylinder': return { kind: 'cylinder', startInBodyFrameMeters: part.start_in_body_frame_meters,
      endInBodyFrameMeters: part.end_in_body_frame_meters, radiusMeters: part.radius_meters, appearance: part.appearance };
  }
}

export class RecordedSceneDrawing {
  readonly root = new THREE.Group();
  readonly bodies = new THREE.Group();
  private readonly path: SweptPathDrawing;
  private readonly markerDots: THREE.Mesh<THREE.SphereGeometry>[] = [];

  constructor({ description, assets }: RecordedScene, palette: ModelPalette) {
    this.root.rotation.x = Math.PI / 2;
    this.root.add(this.bodies);
    const byName = new Map(description.bodies.map(({ name }) => {
      const body = new THREE.Group();
      body.name = name;
      this.bodies.add(body);
      return [name, body];
    }));
    for (const { name, origin_meters, rotation_wxyz: [w, x, y, z] } of assets.world_markers ?? []) {
      const marker = new THREE.Group();
      marker.name = name;
      marker.position.set(...origin_meters);
      marker.quaternion.set(x, y, z, w);
      const { dot, axes } = frameMarker(palette);
      marker.add(dot, axes);
      this.root.add(marker);
      this.markerDots.push(dot);
    }
    for (const part of assets.visual_definition?.parts ?? []) {
      const body = byName.get(part.body_name)!;
      if (part.shape === 'axes') {
        const axes = axesLines(part.length_meters, [viewColors.axisX, viewColors.axisY, viewColors.axisZ], palette.frameAxes);
        axes.position.set(...part.origin_in_body_frame_meters);
        body.add(axes);
        continue;
      }
      const shape = solid(part);
      body.add(solidPartMesh(shape, palette.byAppearance[shape.appearance]!));
      if (shape.kind === 'box' && shape.appearance === 'shell') {
        const outline = new THREE.LineSegments(roundedBoxOutline(shape.sizeMeters, shape.cornerRadiusMeters), palette.shellOutline);
        outline.position.set(...shape.centerInBodyFrameMeters);
        outline.renderOrder = 4;
        body.add(outline);
      }
    }
    const visual = assets.visual_definition;
    const sections = new Map<string, RecordedWheelSection>();
    for (const { section, interfaces } of visual?.wheel_sections ?? []) {
      for (const name of interfaces) sections.set(name, section);
    }
    for (const placement of description.wheel_placements) {
      const wheel = sections.get(placement.interface_name) ?? visual?.wheel_visual;
      const sizes = wheel ? {
        widthMeters: wheel.width_meters, backFaceOffsetMeters: wheel.back_face_offset_meters,
        flangeHeightMeters: wheel.flange_height_meters, flangeThicknessMeters: wheel.flange_thickness_meters,
        rimDepthMeters: wheel.rim_depth_meters, webThicknessMeters: wheel.web_thickness_meters,
        hubRadiusMeters: wheel.hub_radius_meters, hubLengthMeters: wheel.hub_length_meters,
      } : standardWheelSectionSizes;
      const radius = placement.nominal_rolling_radius_meters;
      const section = buildWheelSection(radius, sizes);
      const group = new THREE.Group();
      group.position.set(...placement.datum_in_wheel_body_frame_meters);
      const axis = new THREE.Vector3(...placement.spin_axis_in_wheel_body_frame);
      if (placement.side === 'left') axis.negate();
      group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
      group.add(new THREE.Mesh(section.body, palette.wheelBody), new THREE.Mesh(section.tread, palette.wheelTread));
      if (wheel?.rim_marker) {
        const marker = new THREE.Mesh(new THREE.BoxGeometry(radius * 0.05, 0.002, sizes.rimDepthMeters), palette.wheelTread);
        marker.position.set(0, sizes.widthMeters - sizes.backFaceOffsetMeters, radius - sizes.rimDepthMeters / 2);
        group.add(marker);
      }
      byName.get(placement.wheel_body_name)!.add(group);
    }
    this.path = new SweptPathDrawing(palette);
    const path = assets.track_drawing;
    if (path) {
      this.path.update({
        pathFrames: path.path_frames.map(sectionFrame), pathExtensionLengths: path.path_extension_lengths_meters,
        sweptSections: path.swept_sections, sectionFrames: path.section_frames.map((frames) => frames.map(sectionFrame)),
      });
      this.root.add(this.path.root);
    }
  }

  fitMarksToScreen(camera: THREE.PerspectiveCamera, heightPixels: number): void {
    const scale = markScaleForView(camera, heightPixels);
    for (const dot of this.markerDots) dot.scale.setScalar(scale(dot, dot.geometry.parameters.radius, minimumMarkRadiusPixels));
  }

  /** The camera follows the centroid of the recorded body origins, including seeks. */
  setFrame(frame: RecordedSceneFrame): THREE.Vector3 {
    const travel = new THREE.Vector3();
    // The recorded wheel-body pose already includes the spin at this sample.
    frame.bodies.forEach((pose, i) => {
      const body = this.bodies.children[i]!;
      travel.sub(body.position);
      body.position.set(...pose.position_meters);
      travel.add(body.position);
      const [w, x, y, z] = pose.orientation_wxyz;
      body.quaternion.set(x, y, z, w);
    });
    return travel.divideScalar(frame.bodies.length).applyQuaternion(this.root.quaternion);
  }

  dispose(): void {
    this.path.update(null);
    this.root.traverse((object) => {
      if (object instanceof THREE.Mesh || object instanceof THREE.Line) object.geometry.dispose();
    });
  }
}
