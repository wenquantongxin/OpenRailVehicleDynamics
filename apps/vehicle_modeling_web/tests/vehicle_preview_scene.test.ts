import assert from 'node:assert/strict';
import { test } from 'node:test';
import * as THREE from 'three';

import { SweptPathDrawing } from '../src/scene/swept_profile_meshes.ts';
import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import { assignPartsToDrawnBodies, defaultSceneDisplay, VehiclePreviewScene } from '../src/scene/vehicle_preview_scene.ts';
import { readPreview, readVisualGeometry, sameElement, type ElementReference } from '../src/service/vehicle_modeling_service_protocol.ts';

// The drawing is built from the preview alone: poses, parts in their body's
// frame, marks at the drawn places, each drawing showing the element the
// preview names. Checked through world positions, which is what the camera
// sees. The frame shares its name with a body on purpose: names are shared
// across kinds, elements are not.

// A quarter turn about the drawing frame's z axis: body x points along drawing y.
const quarterTurn = [
  [0, -1, 0],
  [1, 0, 0],
  [0, 0, 1],
];
const identity = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

const turnedBody = { kind: 'kind_body', name: 'turned' };
const frameNamedLikeBody = { kind: 'kind_frame', name: 'turned' };
// A rigid wheelset turning its two wheels, and a wheel turning on its own body.
const wheelset = { kind: 'kind_body', name: 'wheelset' };
const ownWheelBody = { kind: 'kind_body', name: 'own_wheel' };
const leftWheel = { kind: 'kind_interface', name: 'wheelset.left' };
const rightWheel = { kind: 'kind_interface', name: 'wheelset.right' };
const ownWheel = { kind: 'kind_interface', name: 'own_wheel.right' };
// The joint the independently rotating wheel turns in, at the wheel's datum: inside the wheel, as seen from above.
const bearing = { kind: 'kind_hinge', name: 'own_wheel_bearing' };

const previewJson = {
  grid_frame: null,
  path_frames: [], path_extension_lengths_meters: [0, 0], section_frames: [], swept_sections: [],
  project_revision: 2,
  rigid_bodies: [
    { element: turnedBody, rotation_drawing_from_body: quarterTurn, origin_in_drawing_frame_meters: [4, 1, -2], center_of_mass_in_drawing_frame_meters: [4, 2, -2] },
    { element: wheelset, rotation_drawing_from_body: identity, origin_in_drawing_frame_meters: [8, 0, -0.43], center_of_mass_in_drawing_frame_meters: [8, 0, -0.43] },
    { element: ownWheelBody, rotation_drawing_from_body: identity, origin_in_drawing_frame_meters: [12, 0.75, -0.43], center_of_mass_in_drawing_frame_meters: [12, 0.75, -0.43] },
  ],
  fixed_frames: [{ element: frameNamedLikeBody, rotation_drawing_from_frame: identity, origin_in_drawing_frame_meters: [4, 1, -1] }],
  revolute_joints: [
    { element: { kind: 'kind_hinge', name: 'hinge' }, location_in_drawing_frame_meters: [1, 0, -0.4], axis_in_drawing_frame: [0, 1, 0] },
    { element: bearing, location_in_drawing_frame_meters: [12, 0.75, -0.43], axis_in_drawing_frame: [0, 1, 0] },
  ],
  ball_rpy_joints: [{ element: { kind: 'kind_ball', name: 'ball' }, location_in_drawing_frame_meters: [2, 0, -0.4] }],
  weld_joints: [{ element: { kind: 'kind_weld', name: 'weld' }, location_in_drawing_frame_meters: [3, 0, -0.4] }],
  force_elements: [
    { element: { kind: 'kind_link', name: 'coincident' }, is_constraint: false, reference_end_in_drawing_frame_meters: [0, 1, -1], opposite_end_in_drawing_frame_meters: [0, 1, -1] },
    { element: { kind: 'kind_link', name: 'apart' }, is_constraint: false, reference_end_in_drawing_frame_meters: [0, -1, -1], opposite_end_in_drawing_frame_meters: [3, -1, -1] },
  ],
  wheels: [
    { element: leftWheel, wheel_body: wheelset, datum_in_drawing_frame_meters: [8, -0.75, -0.43], outward_spin_axis_in_drawing_frame: [0, -1, 0], nominal_rolling_radius_meters: 0.43 },
    { element: rightWheel, wheel_body: wheelset, datum_in_drawing_frame_meters: [8, 0.75, -0.43], outward_spin_axis_in_drawing_frame: [0, 1, 0], nominal_rolling_radius_meters: 0.43 },
    { element: ownWheel, wheel_body: ownWheelBody, datum_in_drawing_frame_meters: [12, 0.75, -0.43], outward_spin_axis_in_drawing_frame: [0, 1, 0], nominal_rolling_radius_meters: 0.43 },
  ],
};

const sectionSizes = {
  width_meters: 0.135,
  back_face_offset_meters: 0.07,
  flange_height_meters: 0.028,
  flange_thickness_meters: 0.032,
  rim_depth_meters: 0.045,
  web_thickness_meters: 0.03,
  hub_radius_meters: 0.11,
  hub_length_meters: 0.13,
};

const visualJson = {
  problems: [],
  parts: [
    { element: { kind: 'part_sphere', name: 'nose' }, body: { kind: 'kind_body', name: 'turned' }, shape: 'sphere', appearance: 'structure', center_in_body_frame_meters: [1, 0, 0], radius_meters: 0.2 },
    { element: { kind: 'part_box', name: 'skin' }, body: { kind: 'kind_body', name: 'turned' }, shape: 'box', appearance: 'shell', center_in_body_frame_meters: [0, 0, -1], size_meters: [2, 1, 1], corner_radius_meters: 0 },
    { element: { kind: 'part_sphere', name: 'away' }, body: { kind: 'kind_body', name: 'missing_body' }, shape: 'sphere', appearance: 'dark', center_in_body_frame_meters: [0, 0, 0], radius_meters: 0.1 },
    { element: { kind: 'part_sphere', name: 'gone' }, body: { kind: 'kind_body', name: 'removed' }, shape: 'sphere', appearance: 'dark', center_in_body_frame_meters: [0, 0, 0], radius_meters: 0.1 },
    { element: { kind: 'part_cylinder', name: 'axle' }, body: { kind: 'kind_body', name: 'wheelset' }, shape: 'cylinder', appearance: 'dark', start_in_body_frame_meters: [0, -0.8, 0], end_in_body_frame_meters: [0, 0.8, 0], radius_meters: 0.08 },
  ],
  wheel_sections: [{ section: sectionSizes, interfaces: [leftWheel.name, rightWheel.name, ownWheel.name] }],
};

/** Three's world position of a drawing-frame point: (x, y, z) goes to (x, -z, y). */
function world(x: number, y: number, z: number): THREE.Vector3 {
  return new THREE.Vector3(x, -z, y);
}

const preview = readPreview({ preview: previewJson })!;
const visualGeometry = readVisualGeometry(visualJson);

function build(palette = createModelPalette()) {
  return new VehiclePreviewScene(preview, visualGeometry, palette);
}

function drawingOf(scene: VehiclePreviewScene, element: ElementReference) {
  const drawing = scene.drawings.find((candidate) => sameElement(candidate.element, element));
  assert.ok(drawing, element.name);
  return drawing;
}

const link = (name: string): ElementReference => ({ kind: 'kind_link', name });

function near(actual: THREE.Vector3, expected: THREE.Vector3, what: string): void {
  assert.ok(actual.distanceTo(expected) < 1e-9, `${what}: ${actual.toArray()} vs ${expected.toArray()}`);
}

test('the swept section keeps submillimetre detail far from the origin and is reused across vehicle edits', () => {
  const palette = createModelPalette();
  const points: [number, number, number][] = [[6000, 3000, -10], [6020, 3030, -10], [6040, 3060, -10]];
  const onTrack = readPreview({ preview: { ...previewJson,
    path_frames: points.map((origin, i) => ({ origin, rotation: i === 1 ? quarterTurn : identity })),
    swept_sections: [[[0.72, 0], [0.720074, 0.00004]]],
  } })!;
  const scene = new VehiclePreviewScene(onTrack, visualGeometry, palette);
  const path = new SweptPathDrawing(palette);
  scene.root.add(path.root);
  path.update(onTrack);
  const line = path.root.getObjectByProperty('type', 'Line');
  assert.ok(line instanceof THREE.Line);
  for (const [i, [x, y, z]] of points.entries()) {
    const vertex = new THREE.Vector3().fromBufferAttribute(line.geometry.getAttribute('position'), i);
    near(line.localToWorld(vertex), world(x, y, z), 'centerline');
  }
  const mesh = path.root.getObjectByProperty('type', 'Mesh');
  assert.ok(mesh instanceof THREE.Mesh);
  const vertices = mesh.geometry.getAttribute('position');
  for (const [i, [y, z]] of onTrack.sweptSections[0]!.entries()) {
    const vertex = new THREE.Vector3().fromBufferAttribute(vertices, 2 + i);
    assert.ok(mesh.localToWorld(vertex).distanceTo(world(6020 - y, 3030, -10 + z)) < 0.000002);
  }
  assert.ok(scene.bounds()!.equals(build(palette).bounds()!));
  const next = structuredClone(onTrack);
  next.pathExtensionLengths = [1500, 0];
  path.update(next);
  assert.equal(path.root.getObjectByProperty('type', 'Mesh'), mesh);
  const extension = path.root.children.at(-2)!;
  near(extension.localToWorld(new THREE.Vector3(-1, 0, 0)), world(4500, 3000, -10), 'extended tangent');
  const widened = structuredClone(next);
  widened.sweptSections[0]![0]![0] += 0.03;
  path.update(widened);
  assert.notEqual(path.root.getObjectByProperty('type', 'Mesh'), mesh);

  const diagonal = Math.SQRT1_2;
  const rotation = [[diagonal, -diagonal, 0], [diagonal, diagonal, 0], [0, 0, 1]];
  const sparse = readPreview({ preview: { ...previewJson,
    path_frames: [[6000, 3000, -10], [10000, 7000, -10]].map((origin) => ({ origin, rotation })),
    swept_sections: onTrack.sweptSections,
  } })!;
  path.update(sparse);
  const lastStrip = path.root.children.at(-3)!.getObjectByProperty('type', 'Mesh') as THREE.Mesh;
  const lastVertices = lastStrip.geometry.getAttribute('position');
  const [y, z] = sparse.sweptSections[0]!.at(-1)!;
  const end = lastStrip.localToWorld(new THREE.Vector3().fromBufferAttribute(lastVertices, lastVertices.count - 1));
  assert.ok(end.distanceTo(world(10000 - diagonal * y, 7000 + diagonal * y, -10 + z)) < 0.00001);
});

test('parts hang under their body at its pose, in the body’s own frame', () => {
  const turned = drawingOf(build(), turnedBody);
  assert.equal(turned.parts.length, 2);
  // The nose is one metre along body x, which the quarter turn points along drawing +y.
  const nose = turned.parts.find((part) => part.mesh.geometry instanceof THREE.SphereGeometry)!;
  near(nose.mesh.getWorldPosition(new THREE.Vector3()), world(4, 2, -2), 'nose');
});

test('a part tint changes the surface colour while retaining the style, even in x-ray', () => {
  const palette = createModelPalette();
  const color = '#B54133';
  for (const [appearance, opacity] of [['structure', 1], ['accent', 1], ['dark', 1], ['glass', 0.14], ['floor', 0.6]] as const) {
    const material = palette.partMaterial({ appearance, color });
    assert.ok(material instanceof THREE.MeshStandardMaterial);
    assert.equal(material.color.getHexString(), 'b54133');
    assert.equal(material.opacity, opacity);
    assert.equal(material.transparent, opacity < 1);
    assert.equal(material.depthWrite, opacity === 1);
    assert.equal(palette.partMaterial({ appearance, color }), material);
    const xray = palette.partMaterial({ appearance, color }, true);
    if (opacity < 1) assert.equal(xray, material);
    else {
      assert.ok(xray instanceof THREE.ShaderMaterial);
      assert.equal(xray.uniforms.uColor!.value.getHexString(), 'b54133');
    }
  }
  const shell = palette.partMaterial({ appearance: 'shell', color });
  assert.ok(shell instanceof THREE.ShaderMaterial);
  assert.equal(shell.uniforms.uColor!.value.getHexString(), 'b54133');
  assert.deepEqual(['uBase', 'uEdge', 'uPower'].map(key => shell.uniforms[key]!.value), [0.03, 0.42, 2.6]);
  assert.equal(palette.partMaterial({ appearance: 'shell', color }, true), shell);
  assert.equal(palette.shellOutline(color).color.getHexString(), 'b54133');
  assert.notEqual(palette.shellOutline(color), palette.shellOutline());
  let disposals = 0;
  shell.addEventListener('dispose', () => ++disposals);
  palette.dispose();
  assert.equal(disposals, 1);
});

test('selection temporarily takes precedence over a tinted part and its shell outline', () => {
  const palette = createModelPalette();
  const color = '#178258';
  const geometry = readVisualGeometry({ ...visualJson, parts: visualJson.parts.map(part => ({ ...part, color })) });
  const scene = new VehiclePreviewScene(preview, geometry, palette);
  const [nose, skin] = drawingOf(scene, turnedBody).parts;
  const outline = skin!.outline!.lines;
  for (const mode of ['solid', 'xray'] as const) {
    scene.setDisplay({ ...defaultSceneDisplay, parts: mode });
    scene.setHighlight(nose!.ownElement);
    assert.equal(nose!.mesh.material, mode === 'solid' ? palette.selectedPart : palette.selectedTranslucentPart);
    scene.setHighlight(skin!.ownElement);
    assert.equal(nose!.mesh.material, palette.partMaterial({ appearance: 'structure', color }, mode === 'xray'));
    assert.equal(skin!.mesh.material, palette.selectedTranslucentPart);
    assert.equal(outline.material, palette.shellOutline());
    scene.setHighlight(null);
    assert.equal(skin!.mesh.material, palette.partMaterial({ appearance: 'shell', color }));
    assert.equal(outline.material, palette.shellOutline(color));
  }
  scene.dispose();
  palette.dispose();
});

test('parts whose body is not drawn are left out of the drawing and listed', () => {
  const { withoutBody } = assignPartsToDrawnBodies(visualGeometry, preview);
  assert.deepEqual(
    withoutBody.map((part) => part.element.name),
    ['away', 'gone'],
  );
  const scene = build();
  assert.equal(drawingOf(scene, turnedBody).parts.length, 2);
  assert.equal(
    scene.drawings.some((drawing) => drawing.element.name === 'missing_body' || drawing.element.name === 'removed'),
    false,
  );
});

test('parts use their current owning element after renaming, even after another body takes the old name', () => {
  // The turned body was renamed, and a body created afterwards took its old name.
  const renamed = { kind: 'kind_body', name: 'renamed' };
  const createdUnderOldName = { kind: 'kind_body', name: 'turned' };
  const [turned, ...wheelBodies] = previewJson.rigid_bodies;
  const afterRename = readPreview({
    preview: {
      ...previewJson,
      rigid_bodies: [{ ...turned, element: renamed }, { ...turned, element: createdUnderOldName }, ...wheelBodies],
    },
  })!;
  const geometryAfterRename = { ...visualGeometry, parts: visualGeometry.parts.map((part) => sameElement(part.body, turnedBody) ? { ...part, body: renamed } : part) };
  const scene = new VehiclePreviewScene(afterRename, geometryAfterRename, createModelPalette());
  assert.equal(drawingOf(scene, renamed).parts.length, 2);
  assert.equal(drawingOf(scene, createdUnderOldName).parts.length, 0);
  assert.deepEqual(
    assignPartsToDrawnBodies(geometryAfterRename, afterRename).withoutBody.map((part) => part.element.name),
    ['away', 'gone'],
  );
});

test('force elements have a single diamond where their ends meet and a line between distinct ends', () => {
  const scene = build();
  const point = drawingOf(scene, link('coincident')).marks[0]!;
  assert.equal(point.shape, 'diamond');
  near(point.mesh.getWorldPosition(new THREE.Vector3()), world(0, 1, -1), 'point');
  const line = drawingOf(scene, link('apart')).marks[0]!;
  assert.equal(line.shape, 'link');
  const box = new THREE.Box3().setFromObject(line.mesh);
  assert.ok(Math.abs(box.max.x - box.min.x - 3) < 1e-6, 'the line spans the three metres between its ends');
  near(box.getCenter(new THREE.Vector3()), world(1.5, -1, -1), 'line centre');
});

test('joints are marks at their locations, a revolute joint along its axis', () => {
  const scene = build();
  const hinge = drawingOf(scene, { kind: 'kind_hinge', name: 'hinge' }).marks[0]!;
  const box = new THREE.Box3().setFromObject(hinge.mesh);
  // The axis is drawing +y, which is three's +z.
  // The short shaft spans 30 units along the axis, the ring spans 20 across it.
  assert.ok(Math.abs((box.max.z - box.min.z) / (box.max.x - box.min.x) - 1.5) < 1e-6);
  near(drawingOf(scene, { kind: 'kind_ball', name: 'ball' }).marks[0]!.mesh.getWorldPosition(new THREE.Vector3()), world(2, 0, -0.4), 'ball');
  near(drawingOf(scene, { kind: 'kind_weld', name: 'weld' }).marks[0]!.mesh.getWorldPosition(new THREE.Vector3()), world(3, 0, -0.4), 'weld');
});

test('frames are hidden until asked for, and a selected frame shows anyway', () => {
  const scene = build();
  const frame = drawingOf(scene, frameNamedLikeBody);
  assert.equal(scene.shown(frame), false);
  scene.setDisplay({ ...defaultSceneDisplay, frames: true });
  assert.equal(scene.shown(frame), true);
  scene.setDisplay(defaultSceneDisplay);
  scene.setHighlight(frameNamedLikeBody);
  assert.equal(scene.shown(frame), true);
});

test('only a selected body shows its center of mass, in every parts mode, without changing what can be picked', () => {
  const scene = build();
  const point = scene.root.getObjectByName('center-of-mass');
  assert.ok(point instanceof THREE.Points && point.material instanceof THREE.PointsMaterial);
  const pickedAtCenter = new THREE.Raycaster(world(4, 5, -2), new THREE.Vector3(0, 0, -1));
  const nose = { kind: 'part_sphere', name: 'nose' };
  scene.setHighlight(turnedBody);
  assert.equal(point.visible, false, 'off by default');
  assert.deepEqual(scene.pick(pickedAtCenter), nose);
  for (const parts of ['solid', 'xray', 'hidden'] as const) {
    scene.setDisplay({ ...defaultSceneDisplay, parts, centerOfMass: true });
    assert.ok(point.visible);
    near(point.getWorldPosition(new THREE.Vector3()), world(4, 2, -2), 'the position supplied in the drawing frame');
    assert.equal(point.material.depthTest, false);
    assert.equal(point.material.depthWrite, false);
    assert.deepEqual(scene.pick(pickedAtCenter), nose);
  }
  for (const selection of [nose, frameNamedLikeBody, null]) {
    scene.setHighlight(selection);
    assert.equal(point.visible, false);
  }
});

test('a body without shapes still has a 16-pixel center of mass at every zoom, outside its framing bounds', () => {
  const scene = new VehiclePreviewScene(preview, null, createModelPalette());
  const bounds = scene.bounds();
  assert.ok(bounds && !bounds.containsPoint(world(4, 2, -2)));
  scene.setDisplay({ ...defaultSceneDisplay, centerOfMass: true });
  scene.setHighlight(turnedBody);
  assert.equal(drawingOf(scene, turnedBody).parts.length, 0);
  const point = scene.root.getObjectByName('center-of-mass');
  assert.ok(point instanceof THREE.Points && point.visible && point.material instanceof THREE.PointsMaterial);
  assert.deepEqual(scene.bounds(), bounds);
  const camera = new THREE.PerspectiveCamera(30, 1, 0.1, 1000);
  for (const distance of [1, 200]) {
    camera.position.copy(world(4, 2, -2)).add(new THREE.Vector3(0, 0, distance));
    scene.fitMarksToScreen(camera, 800);
    assert.equal(point.material.size, 16);
    assert.equal(point.material.sizeAttenuation, false);
  }
  assert.equal(scene.pick(new THREE.Raycaster(world(4, 5, -2), new THREE.Vector3(0, 0, -1))), null);
});

test('selecting a body recolours all its parts and nothing else, not even a frame of the same name', () => {
  const palette = createModelPalette();
  const scene = build(palette);
  scene.setHighlight(turnedBody);
  const selectedMaterials = new Set([palette.selectedPart, palette.selectedTranslucentPart, palette.selectedMark]);
  for (const drawing of scene.drawings) {
    const meshes = [...drawing.parts.map((part) => part.mesh), ...drawing.marks.map((each) => each.mesh)];
    const highlighted = meshes.filter((mesh) => selectedMaterials.has(mesh.material as THREE.Material)).length;
    assert.equal(highlighted, sameElement(drawing.element, turnedBody) ? meshes.length : 0, `${drawing.element.kind} ${drawing.element.name}`);
  }
});

test('a click picks what it hits; through x-ray parts, a mark comes before the body around it', () => {
  const scene = build();
  const raycaster = new THREE.Raycaster();
  // Through the shell of the turned body (drawing x 3.5..4.5, y 0.5..1.5, z -3.5..-2.5) onto the frame inside it.
  scene.setDisplay({ ...defaultSceneDisplay, frames: true });
  raycaster.set(world(4, 1, -10), new THREE.Vector3(0, -1, 0));
  assert.deepEqual(scene.pick(raycaster), turnedBody);
  scene.setDisplay({ ...defaultSceneDisplay, parts: 'xray', frames: true });
  assert.deepEqual(scene.pick(raycaster), frameNamedLikeBody);
  // The exposed part of the frame's x axis also follows the shell's occlusion.
  raycaster.params.Line.threshold = 0.005;
  raycaster.set(world(4.2, 1, -10), new THREE.Vector3(0, -1, 0));
  assert.deepEqual(scene.pick(raycaster), frameNamedLikeBody);
  scene.setDisplay({ ...defaultSceneDisplay, frames: true });
  assert.deepEqual(scene.pick(raycaster), turnedBody);
});

test('with a body or one of its solids selected, another solid on that body is picked directly', () => {
  const palette = createModelPalette();
  const scene = build(palette);
  const nose = { kind: 'part_sphere', name: 'nose' };
  const skin = { kind: 'part_box', name: 'skin' };
  const ray = new THREE.Raycaster();
  const down = new THREE.Vector3(0, -1, 0);
  // Approach the nose along drawing y, clear of the shell above it.
  ray.set(world(4, 5, -2), new THREE.Vector3(0, 0, -1));
  assert.deepEqual(scene.pick(ray), turnedBody);
  scene.setHighlight(turnedBody);
  assert.deepEqual(scene.pick(ray), nose);
  scene.setHighlight(nose);
  const meshes = drawingOf(scene, turnedBody).parts;
  assert.equal(meshes.find((part) => sameElement(part.ownElement, nose))?.mesh.material, palette.selectedPart);
  assert.notEqual(meshes.find((part) => sameElement(part.ownElement, skin))?.mesh.material, palette.selectedTranslucentPart);
  ray.set(world(4, 1, -10), down);
  assert.deepEqual(scene.pick(ray), skin);
  ray.set(world(8, -0.75, -5), down);
  assert.deepEqual(scene.pick(ray), wheelset);
});

test('zoom keeps point symbols within their screen size limits and links at their actual length', () => {
  const scene = build();
  const camera = new THREE.PerspectiveCamera(30, 1, 0.1, 1000);
  const point = drawingOf(scene, link('coincident')).marks[0]!;
  const linkMark = drawingOf(scene, link('apart')).marks[0]!;
  for (const [distance, factor] of [[200, 0.8], [0.5, 1]] as const) {
    camera.position.copy(world(0, 1, -1)).add(new THREE.Vector3(0, 0, distance));
    scene.fitMarksToScreen(camera, 800);
    const metersPerPixel = camera.getViewSize(distance, new THREE.Vector2()).y / 800;
    assert.ok(Math.abs(point.mesh.scale.x / metersPerPixel - factor) < 1e-8);
    assert.equal(linkMark.mesh.scale.x, 1, 'a line keeps its length');
  }
});

test('a selected frame’s axes are drawn over everything and grown to be read from afar; a frame not selected keeps its axes as they are', () => {
  const palette = createModelPalette();
  const scene = build(palette);
  const axes = drawingOf(scene, frameNamedLikeBody).companions[0] as THREE.LineSegments;
  const camera = new THREE.PerspectiveCamera(30, 1, 0.1, 1000);
  camera.position.copy(world(4, 1, -1)).add(new THREE.Vector3(0, 0, 200));
  scene.setDisplay({ ...defaultSceneDisplay, frames: true });
  scene.fitMarksToScreen(camera, 800);
  assert.deepEqual([axes.scale.x, axes.material, axes.renderOrder], [1, palette.frameAxes, 0]);
  scene.setHighlight(frameNamedLikeBody);
  scene.fitMarksToScreen(camera, 800);
  assert.equal(axes.material, palette.selectedFrameAxes);
  assert.equal(palette.selectedFrameAxes.depthTest, false, 'drawn over the parts around it');
  assert.ok(axes.renderOrder > 0);
  assert.ok(axes.scale.x > 1, 'grown when seen from afar');
  camera.position.copy(world(4, 1, -1)).add(new THREE.Vector3(0, 0, 0.5));
  scene.fitMarksToScreen(camera, 800);
  assert.equal(axes.scale.x, 1, 'never drawn shorter than they are');
  scene.setHighlight(turnedBody);
  camera.position.copy(world(4, 1, -1)).add(new THREE.Vector3(0, 0, 200));
  scene.fitMarksToScreen(camera, 800);
  assert.deepEqual([axes.scale.x, axes.material], [1, palette.frameAxes], 'as they were once another element is selected');
});

/** The meshes of one wheel: those standing for its contact interface. */
function wheelMeshes(scene: VehiclePreviewScene, wheel: ElementReference): THREE.Mesh[] {
  return scene.drawings.flatMap((drawing) => drawing.parts.filter((part) => sameElement(part.ownElement, wheel)).map((part) => part.mesh));
}

test('a wheel is a part of the body it turns with: a rigid wheelset and its two wheels are one drawing', () => {
  const scene = build();
  const drawing = drawingOf(scene, wheelset);
  const left = wheelMeshes(scene, leftWheel);
  const right = wheelMeshes(scene, rightWheel);
  assert.ok(left.length > 0 && right.length > 0);
  assert.deepEqual(
    new Set(drawing.parts.map((part) => part.mesh)),
    new Set([...drawing.parts.filter((part) => part.selectablePart).map((part) => part.mesh), ...left, ...right]),
  );
  assert.equal(drawing.parts.filter((part) => part.selectablePart).length, 1, 'the axle');
});

test('wheels are drawn on their owning body, at the datum and about the outward spin axis', () => {
  const scene = build();
  const own = drawingOf(scene, ownWheelBody);
  assert.deepEqual(new Set(own.parts.map((part) => part.mesh)), new Set(wheelMeshes(scene, ownWheel)));
  for (const [wheel, datum, outward] of [
    [leftWheel, world(8, -0.75, -0.43), world(0, -1, 0)],
    [rightWheel, world(8, 0.75, -0.43), world(0, 1, 0)],
  ] as const) {
    const turning = wheelMeshes(scene, wheel)[0]!.parent!;
    near(turning.getWorldPosition(new THREE.Vector3()), datum, `${wheel.name} datum`);
    near(new THREE.Vector3(0, 1, 0).applyQuaternion(turning.getWorldQuaternion(new THREE.Quaternion())), outward, `${wheel.name} axis`);
  }
});

test('wheels use the section assigned to their interface, or the standard section when none is assigned', () => {
  const wheelSize = (scene: VehiclePreviewScene, wheel: ElementReference): number[] => {
    const geometry = wheelMeshes(scene, wheel)[0]!.geometry;
    geometry.computeBoundingBox();
    return geometry.boundingBox!.getSize(new THREE.Vector3()).toArray();
  };
  const palette = createModelPalette();
  const ordinary = new VehiclePreviewScene(preview, null, palette);
  const distinctSections = readVisualGeometry({ ...visualJson, wheel_sections: [
    { section: { ...sectionSizes, width_meters: 0.3, back_face_offset_meters: 0.15 }, interfaces: [leftWheel.name] },
    { section: sectionSizes, interfaces: [rightWheel.name] },
  ] });
  const scene = new VehiclePreviewScene(preview, distinctSections, palette);
  assert.notDeepEqual(wheelSize(scene, leftWheel), wheelSize(scene, rightWheel));
  assert.deepEqual(wheelSize(scene, rightWheel), wheelSize(build(), rightWheel));
  assert.deepEqual(wheelSize(scene, ownWheel), wheelSize(ordinary, ownWheel));
});

test('a click on a wheel picks the body it turns with', () => {
  const scene = build();
  const raycaster = new THREE.Raycaster();
  // Straight down onto the top of the independently rotating wheel's tread.
  raycaster.set(world(12, 0.75, -2), new THREE.Vector3(0, -1, 0));
  assert.deepEqual(scene.pick(raycaster), ownWheelBody);
  raycaster.set(world(8, -0.75, -2), new THREE.Vector3(0, -1, 0));
  assert.deepEqual(scene.pick(raycaster), wheelset);
});

test('what is drawn is what a ray can pick: a wheel highlighted while parts are hidden hides the joint behind it and picks its body', () => {
  const scene = build();
  const raycaster = new THREE.Raycaster();
  // Straight down onto the top of the independently rotating wheel, with its bearing behind it.
  raycaster.set(world(12, 0.75, -2), new THREE.Vector3(0, -1, 0));
  scene.setDisplay({ ...defaultSceneDisplay, parts: 'hidden' });
  assert.deepEqual(scene.pick(raycaster), bearing, 'the hidden wheel is passed through');
  scene.setHighlight(ownWheel);
  assert.deepEqual(scene.pick(raycaster), ownWheelBody, 'the highlighted wheel is drawn, solid, in front of the bearing');
  // A wheel that is not drawn cannot be picked.
  raycaster.set(world(8, -0.75, -2), new THREE.Vector3(0, -1, 0));
  assert.equal(scene.pick(raycaster), null);
  // The selection highlight is visible through the wheel. The solid in front still takes the click.
  scene.setDisplay(defaultSceneDisplay);
  scene.setHighlight(bearing);
  raycaster.set(world(12, 0.75, -2), new THREE.Vector3(0, -1, 0));
  assert.deepEqual(scene.pick(raycaster), ownWheelBody);
});

test('selecting a contact interface highlights its wheel alone, also while parts are hidden; selecting the body highlights all its wheels', () => {
  const palette = createModelPalette();
  const scene = build(palette);
  const highlightedMeshes = (): THREE.Mesh[] =>
    scene.drawings.flatMap((drawing) => drawing.parts.map((part) => part.mesh)).filter((mesh) => mesh.material === palette.selectedPart);
  scene.setDisplay({ ...defaultSceneDisplay, parts: 'hidden' });
  scene.setHighlight(rightWheel);
  assert.deepEqual(new Set(highlightedMeshes()), new Set(wheelMeshes(scene, rightWheel)));
  assert.ok(wheelMeshes(scene, rightWheel).every((mesh) => mesh.visible));
  assert.ok(wheelMeshes(scene, leftWheel).every((mesh) => !mesh.visible));
  scene.setDisplay(defaultSceneDisplay);
  scene.setHighlight(wheelset);
  assert.deepEqual(new Set(highlightedMeshes()), new Set(drawingOf(scene, wheelset).parts.map((part) => part.mesh)));
});
