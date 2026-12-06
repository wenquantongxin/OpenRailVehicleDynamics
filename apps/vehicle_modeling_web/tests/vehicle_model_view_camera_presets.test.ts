import assert from 'node:assert/strict';
import { test } from 'node:test';
import * as THREE from 'three';

import { framedBox, viewPlacement, viewPresets } from '../src/scene/vehicle_model_view_camera_presets.ts';
import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import { VehiclePreviewScene } from '../src/scene/vehicle_preview_scene.ts';
import { readPreview, readVisualGeometry } from '../src/service/vehicle_modeling_service_protocol.ts';

// Each preset is checked the way the view uses it: a real perspective camera
// placed where the preset says, looking at its target with the vertical up.
// Every corner of the framed box must project inside the picture, and the
// box must fill it to the margin, unless the one-metre clearance governed. A
// drawing narrower than three metres along or across is framed as that wide.

const boxes: Record<string, THREE.Box3> = {
  vehicle: new THREE.Box3(new THREE.Vector3(-11, 0, -1.6), new THREE.Vector3(11, 3.9, 1.6)),
  offset: new THREE.Box3(new THREE.Vector3(2, 0.2, -3), new THREE.Vector3(9, 1.4, -0.5)),
  tiny: new THREE.Box3(new THREE.Vector3(-0.05, 0, -0.05), new THREE.Vector3(0.05, 0.1, 0.05)),
};

test('every preset frames every box inside the picture, at every aspect', () => {
  for (const preset of viewPresets) {
    for (const [name, drawn] of Object.entries(boxes)) {
      const box = framedBox(drawn);
      for (const aspect of [16 / 10, 4 / 3, 0.8]) {
        const placement = viewPlacement(preset, drawn, aspect);
        const camera = new THREE.PerspectiveCamera(placement.fov, aspect, 0.01, 5000);
        camera.position.copy(placement.position);
        camera.lookAt(placement.target);
        camera.updateMatrixWorld(true);
        const toCamera = placement.position.clone().sub(placement.target).normalize();
        let largest = 0;
        let nearestDepth = Infinity;
        for (let corner = 0; corner < 8; ++corner) {
          const point = new THREE.Vector3(corner & 1 ? box.max.x : box.min.x, corner & 2 ? box.max.y : box.min.y, corner & 4 ? box.max.z : box.min.z);
          nearestDepth = Math.min(nearestDepth, -point.clone().sub(placement.target).dot(toCamera));
          const projected = point.project(camera);
          largest = Math.max(largest, Math.abs(projected.x), Math.abs(projected.y));
        }
        const label = `${preset} / ${name} / ${aspect}`;
        assert.ok(largest <= 1, `${label}: a corner leaves the picture (${largest})`);
        const clearanceGoverned = Math.abs(placement.position.distanceTo(placement.target) - (1 - nearestDepth)) < 1e-9;
        assert.ok(largest > 0.9 || clearanceGoverned, `${label}: the box fills only ${largest} of the picture`);
      }
    }
  }
});

test('refitting an orbit view to a relocated vehicle preserves its direction and field of view', () => {
  const camera = new THREE.PerspectiveCamera(22, 1.6, 0.05, 2000);
  camera.position.set(17, 9, 4);
  camera.lookAt(1, -2, 3);
  const moved = boxes.vehicle!.clone().translate(new THREE.Vector3(300, 5, -42));
  const placement = viewPlacement(camera, moved, camera.aspect);
  assert.ok(placement.target.equals(moved.getCenter(new THREE.Vector3())));
  assert.equal(placement.fov, camera.fov);
  const direction = placement.target.clone().sub(placement.position).normalize();
  assert.ok(direction.distanceTo(camera.getWorldDirection(new THREE.Vector3())) < 1e-12);
});

test('a drawing at least three metres along and across is framed as it is; a smaller one as three metres wide about its centre, its height as it is', () => {
  assert.deepEqual(framedBox(boxes['vehicle']!), boxes['vehicle'], 'a vehicle 22 m long and 3.2 m wide');
  const cube = new THREE.Box3(new THREE.Vector3(-0.5, 0, -0.5), new THREE.Vector3(0.5, 1, 0.5));
  assert.deepEqual(framedBox(cube), new THREE.Box3(new THREE.Vector3(-1.5, 0, -1.5), new THREE.Vector3(1.5, 1, 1.5)));
  const long = new THREE.Box3(new THREE.Vector3(0, 0, -0.5), new THREE.Vector3(10, 1, 0.5));
  assert.deepEqual(framedBox(long), new THREE.Box3(new THREE.Vector3(0, 0, -1.5), new THREE.Vector3(10, 1, 1.5)), 'only what is narrow is widened');
  assert.deepEqual(framedBox(boxes['offset']!), new THREE.Box3(new THREE.Vector3(2, 0.2, -3.25), new THREE.Vector3(9, 1.4, -0.25)), 'about the centre, wherever it is');
});

test('the plan looks down with forward to the right of the picture', () => {
  const placement = viewPlacement('plan', boxes['vehicle']!, 1.6);
  const camera = new THREE.PerspectiveCamera(placement.fov, 1.6, 0.01, 5000);
  camera.position.copy(placement.position);
  camera.lookAt(placement.target);
  camera.updateMatrixWorld(true);
  const ahead = placement.target.clone().add(new THREE.Vector3(5, 0, 0)).project(camera);
  const centre = placement.target.clone().project(camera);
  assert.ok(placement.position.y > placement.target.y + 10);
  assert.ok(ahead.x > centre.x + 0.1 && Math.abs(ahead.y - centre.y) < 0.05);
});

test('an empty body gains camera bounds with its first solid shape', () => {
  const body = { kind: 'kind_body', name: 'placed' };
  const preview = readPreview({
    preview: {
      grid_frame: null,
      path_frames: [], path_extension_lengths_meters: [0, 0], section_frames: [], swept_sections: [],
      project_revision: 0,
      rigid_bodies: [{
        element: body,
        rotation_drawing_from_body: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        origin_in_drawing_frame_meters: [10, 0, 0],
        center_of_mass_in_drawing_frame_meters: [11, 0, 0],
      }],
      fixed_frames: [], revolute_joints: [], ball_rpy_joints: [], weld_joints: [],
      force_elements: [], wheels: [],
    },
  })!;
  const palette = createModelPalette();
  assert.equal(new VehiclePreviewScene(preview, null, palette).bounds(), null);
  const geometry = readVisualGeometry({
    parts: [{
      element: { kind: 'part_box', name: 'box' }, body, shape: 'box', appearance: 'structure',
      center_in_body_frame_meters: [0, 0, 0], size_meters: [1, 1, 1], corner_radius_meters: 0,
    }],
    wheel_sections: [], problems: [],
  });
  const bounds = new VehiclePreviewScene(preview, geometry, palette).bounds();
  assert.ok(bounds);
  const view = viewPlacement('overview', bounds, 1);
  assert.deepEqual(view.target.toArray(), [10, 0, 0]);
  assert.ok(view.position.toArray().every(Number.isFinite));
});
