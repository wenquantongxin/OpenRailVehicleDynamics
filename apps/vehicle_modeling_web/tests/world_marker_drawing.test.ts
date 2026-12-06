import assert from 'node:assert/strict';
import { test } from 'node:test';
import * as THREE from 'three';

import { RecordedSceneDrawing } from '../src/scene/recorded_scene_drawing.ts';
import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import { defaultSceneDisplay, VehiclePreviewScene } from '../src/scene/vehicle_preview_scene.ts';
import type { Preview, Vector3 } from '../src/service/vehicle_modeling_service_protocol.ts';

const marker = { kind: 'fixed_frame', name: 'rotor/pivot' };
const joint = { kind: 'weld_joint', name: 'rotor/support' };
const origin: Vector3 = [0, 0, -0.5];
const preview: Preview = {
  projectRevision: 1, gridFrame: null, pathFrames: [], pathExtensionLengths: [0, 0], sweptSections: [], sectionFrames: [],
  rigidBodies: [], wheels: [], revoluteJoints: [], ballRpyJoints: [], forceElements: [],
  fixedFrames: [{ element: marker, originInDrawingFrameMeters: origin, rotationDrawingFromLocal: [[0, 0, -1], [0, 1, 0], [1, 0, 0]] }],
  weldJoints: [{ element: joint, locationInDrawingFrameMeters: origin }],
};

/** Measure the rendered vertices in the model's world coordinates, including the marker's pose. */
function checkTiltedAxes(root: THREE.Group, dot: THREE.Mesh, axes: THREE.LineSegments) {
  const near = (actual: THREE.Vector3, expected: Vector3) =>
    assert.ok(actual.distanceTo(new THREE.Vector3(...expected)) < 1e-8, `${actual.toArray()} vs ${expected}`);
  assert.ok(dot.visible && axes.visible);
  near(root.worldToLocal(dot.getWorldPosition(new THREE.Vector3())), origin);
  const positions = axes.geometry.getAttribute('position');
  const colors = axes.geometry.getAttribute('color');
  const vertex = (index: number) => root.worldToLocal(axes.localToWorld(new THREE.Vector3().fromBufferAttribute(positions, index)));
  const ends: Vector3[] = [[0, 0, -0.25], [0, 0.25, -0.5], [-0.25, 0, -0.5]];
  assert.equal(positions.count, 6);
  ends.forEach((end, axis) => {
    near(vertex(2 * axis), origin);
    near(vertex(2 * axis + 1), end);
    const rgb = new THREE.Vector3().fromBufferAttribute(colors, 2 * axis + 1).toArray();
    assert.equal(rgb.indexOf(Math.max(...rgb)), axis);
  });
}

function checkDistantDot(scene: VehiclePreviewScene | RecordedSceneDrawing, dot: THREE.Mesh) {
  const camera = new THREE.PerspectiveCamera(30, 1, 0.1, 1000);
  dot.getWorldPosition(camera.position);
  camera.position.z += 100;
  scene.fitMarksToScreen(camera, 800);
  const viewHeight = camera.getViewSize(100, new THREE.Vector2()).y;
  assert.ok(Math.abs(0.025 * dot.scale.x * 800 / viewHeight - 3.5) < 1e-8);
}

test('editing draws a tilted world marker and picks its exposed axes while keeping the joint at the centre', () => {
  const palette = createModelPalette();
  const scene = new VehiclePreviewScene(preview, null, palette);
  const ray = new THREE.Raycaster();
  ray.params.Line.threshold = 0.005;
  const pick = (point: Vector3, direction = new THREE.Vector3(1, 2, 3).normalize()) => {
    const target = scene.root.localToWorld(new THREE.Vector3(...point));
    ray.set(target.addScaledVector(direction, -2), direction);
    return scene.pick(ray);
  };
  assert.equal(pick([-0.2, 0, -0.5]), null);
  scene.setDisplay({ ...defaultSceneDisplay, frames: true });
  const drawing = scene.drawings.find((item) => item.element === marker)!;
  checkTiltedAxes(scene.root, drawing.marks[0]!.mesh, drawing.companions[0] as THREE.LineSegments);
  assert.deepEqual(pick([0, 0, -0.3]), marker);
  assert.deepEqual(pick([0, 0.2, -0.5]), marker);
  assert.deepEqual(pick([-0.2, 0, -0.5]), marker);
  assert.deepEqual(pick(origin), joint);
  assert.deepEqual(pick(origin, new THREE.Vector3(1, 0, 0)), joint, 'an axis seen end-on keeps the centre pick');
  checkDistantDot(scene, drawing.marks[0]!.mesh);
  scene.dispose();
  palette.dispose();
});

test('playback draws the tilted world marker at its recorded pose and follows only the moving body', () => {
  const palette = createModelPalette();
  const scene = new RecordedSceneDrawing({
    frame_count: 1, description: { nominal_sample_period_seconds: 0.5, bodies: [{ name: 'rotor.body' }], wheel_placements: [] },
    assets: { visual_definition: null, world_markers: [{ name: marker.name, origin_meters: origin, rotation_wxyz: [Math.SQRT1_2, 0, -Math.SQRT1_2, 0] }] },
  }, palette);
  const group = scene.root.getObjectByName(marker.name)!;
  assert.equal(group.parent, scene.root);
  const dot = group.children.find((part) => part instanceof THREE.Mesh)!;
  const axes = group.children.find((part) => part instanceof THREE.LineSegments)!;
  checkTiltedAxes(scene.root, dot, axes);
  const travel = scene.setFrame({
    sample_index: 0, time_nanoseconds: 0, time_seconds: 0, wheel_spin_angles_radians: [],
    bodies: [{ position_meters: [3, 0, 0], orientation_wxyz: [0, 0, 1, 0], linear_velocity_meters_per_second: [0, 0, 0], angular_velocity_radians_per_second: [0, 0, 0] }],
  });
  assert.deepEqual(travel.toArray(), [3, 0, 0]);
  checkDistantDot(scene, dot);
  checkTiltedAxes(scene.root, dot, axes);
  scene.dispose();
  palette.dispose();
});
