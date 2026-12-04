import assert from 'node:assert/strict';
import { test } from 'node:test';
import * as THREE from 'three';

import { RecordedSceneDrawing } from '../src/scene/recorded_scene_drawing.ts';
import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import type { RecordedScene, RecordedSceneFrame } from '../src/service/recorded_scene.ts';

test('recorded bodies keep their archived geometry and a wheel takes its recorded spin exactly once', () => {
  const scene: RecordedScene = {
    frame_count: 2,
    description: { nominal_sample_period_seconds: 0.05, bodies: [{ name: 'fixed' }, { name: 'rotor' }], wheel_placements: [{
      wheel_body_name: 'rotor', side: 'right', datum_in_wheel_body_frame_meters: [0, 2, 0],
      spin_axis_in_wheel_body_frame: [0, 1, 0], nominal_rolling_radius_meters: 0.5,
    }] },
    assets: { visual_definition: { parts: [{
      name: 'weight', shape: 'sphere', appearance: 'structure', body_name: 'rotor',
      center_in_body_frame_meters: [1, 0, 0], radius_meters: 0.2,
    }] } },
  };
  const palette = createModelPalette();
  const drawing = new RecordedSceneDrawing(scene, palette);
  const body: RecordedSceneFrame['bodies'][number] = {
    position_meters: [0, 0, 0], orientation_wxyz: [1, 0, 0, 0],
    linear_velocity_meters_per_second: [0, 0, 0], angular_velocity_radians_per_second: [0, 0, 0],
  };
  const initial: RecordedSceneFrame = {
    sample_index: 0, time_nanoseconds: 0, time_seconds: 0, bodies: [body, body], wheel_spin_angles_radians: [0],
  };
  drawing.setFrame(initial);
  const [fixed, rotor] = drawing.bodies.children;
  const [weight, wheel] = rotor!.children;
  const turned: RecordedSceneFrame = {
    sample_index: 1, time_nanoseconds: 50_000_000, time_seconds: 0.05,
    bodies: [body, { ...body, position_meters: [10, 0, 0], orientation_wxyz: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] }],
    wheel_spin_angles_radians: [2.5 * Math.PI],
  };
  const travel = drawing.setFrame(turned);
  assert.deepEqual(travel.toArray(), [5, 0, 0]);
  assert.deepEqual(fixed!.position.toArray(), [0, 0, 0]);
  assert.equal(weight!.parent, rotor);
  assert.ok(wheel!.localToWorld(new THREE.Vector3(1, 0, 0)).distanceTo(new THREE.Vector3(10, 1, 2)) < 1e-12);
  assert.ok(weight!.getWorldPosition(new THREE.Vector3()).distanceTo(new THREE.Vector3(10, 1, 0)) < 1e-12);
  assert.equal(drawing.setFrame(turned).length(), 0);
  assert.equal(drawing.setFrame(initial).add(travel).length(), 0);
  drawing.dispose();
  palette.dispose();
});
