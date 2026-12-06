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
      interface_name: 'rotor.right', wheel_body_name: 'rotor', side: 'right', datum_in_wheel_body_frame_meters: [0, 2, 0],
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

test('each archived interface uses the wheel section of its own definition', () => {
  const section = {
    width_meters: 0.16, back_face_offset_meters: 0.07, flange_height_meters: 0.028, flange_thickness_meters: 0.032,
    rim_depth_meters: 0.045, web_thickness_meters: 0.03, hub_radius_meters: 0.11, hub_length_meters: 0.13, rim_marker: true,
  };
  const scene: RecordedScene = {
    frame_count: 1,
    description: {
      nominal_sample_period_seconds: 0.05, bodies: [{ name: 'axle' }],
      wheel_placements: ['a.right', 'b.left', 'c.right'].map((name) => ({
        interface_name: name, wheel_body_name: 'axle', side: 'right',
        datum_in_wheel_body_frame_meters: [0, 0, 0], spin_axis_in_wheel_body_frame: [0, 1, 0],
        nominal_rolling_radius_meters: 0.5,
      })),
    },
    assets: { visual_definition: { parts: [], wheel_sections: [
      { interfaces: ['a.right', 'c.right'], section },
      { interfaces: ['b.left'], section: { ...section, width_meters: 0.20 } },
    ] } },
  };
  const palette = createModelPalette();
  const drawing = new RecordedSceneDrawing(scene, palette);
  const wheels = drawing.bodies.children[0]!.children;
  assert.deepEqual(wheels.map((wheel) => wheel.children[2]!.position.y),
    [0.16, 0.20, 0.16].map((width) => width - section.back_face_offset_meters));
  drawing.dispose();
  palette.dispose();
});

test('playback draws archived part tints on shells, their outlines and individual solids', () => {
  const palette = createModelPalette();
  const scene: RecordedScene = {
    frame_count: 1,
    description: { nominal_sample_period_seconds: 0.05, bodies: [{ name: 'body' }], wheel_placements: [] },
    assets: { visual_definition: { parts: [
      { shape: 'box', name: 'cover', body_name: 'body', appearance: 'shell', color: '#822845',
        center_in_body_frame_meters: [0, 0, 0], size_meters: [1, 1, 1] },
      { shape: 'cylinder', name: 'pin', body_name: 'body', appearance: 'structure', color: '#178258',
        start_in_body_frame_meters: [0, 0, 0], end_in_body_frame_meters: [1, 0, 0], radius_meters: 0.1 },
      { shape: 'sphere', name: 'ball', body_name: 'body', appearance: 'structure',
        center_in_body_frame_meters: [0, 0, 0], radius_meters: 0.1 },
    ] } },
  };
  const drawing = new RecordedSceneDrawing(scene, palette);
  const [cover, outline, pin, ball] = drawing.bodies.children[0]!.children;
  assert.ok(cover instanceof THREE.Mesh && outline instanceof THREE.LineSegments &&
    pin instanceof THREE.Mesh && ball instanceof THREE.Mesh);
  assert.equal(cover.material, palette.partMaterial({ appearance: 'shell', color: '#822845' }));
  assert.equal(outline.material, palette.shellOutline('#822845'));
  assert.equal(pin.material, palette.partMaterial({ appearance: 'structure', color: '#178258' }));
  assert.equal(ball.material, palette.partMaterial({ appearance: 'structure' }));
  drawing.dispose();
  palette.dispose();
});
