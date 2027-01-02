import * as THREE from 'three';

import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import { VehiclePreviewScene } from '../src/scene/vehicle_preview_scene.ts';
import { fetchProjectStartingPoints } from '../src/service/fetch_project_starting_points.ts';
import { fetchVehicleProjectsDirectory } from '../src/service/fetch_vehicle_projects_directory.ts';
import { modelingServerCommandChannel } from '../src/service/modeling_server_command_channel.ts';
import { VehicleEditingSession } from '../src/session/vehicle_editing_session.ts';

// Camera directions from the model towards the eye, in Three's y-up scene.
const views: Record<string, [number, number, number]> = {
  single_body: [1, 0.8, -1.3],
  double_pendulum: [1, 1, -0.55],
  thrown_wing_nut: [0.5, 0.8, -1],
  spring_four_bar: [0.2, 0.25, -1],
  pantograph: [0.35, 0.25, -1],
  orthogonal_sliders: [-1, 0.48, -0.34],
  geared_pendulum: [0.3, 0.2, -1],
  rectangular_bricard: [0.8, 0.9, -1],
  Stand: [1, 0.22, -0.65],
  GZ18: [1, 0.19, -0.41],
  IRW: [1, 0.19, -0.41],
  three_car: [1, 0.15, -0.25],
  VTT: [1, 0.21, -0.38],
};

const width = 320;
const height = 240;

// The two empty starting points have no vehicle. Show a short length of
// track or road, with sleepers or lane markings legible at card size.
function routeSymbol(rail: boolean) {
  const route = new THREE.Group();
  function block(color: string, length: number, height: number, width: number, x: number, y: number, z: number) {
    const part = new THREE.Mesh(new THREE.BoxGeometry(length, height, width), new THREE.MeshStandardMaterial({ color }));
    part.position.set(x, y, z);
    route.add(part);
  }
  if (rail) {
    for (let i = -3; i <= 3; ++i) block('#977557', 0.32, 0.18, 2.6, i * 0.75, 0, 0);
    for (const side of [-1, 1]) block('#53687c', 5.6, 0.24, 0.18, 0, 0.21, side * 0.8);
  } else {
    block('#596b7d', 5.6, 0.18, 2.8, 0, 0, 0);
    for (const side of [-1, 1]) block('#ffffff', 5.6, 0.01, 0.07, 0, 0.095, side * 1.23);
    for (let i = -2; i <= 2; ++i) block('#ffffff', 0.62, 0.01, 0.10, i * 1.1, 0.095, 0);
  }
  return route;
}

// Fit visible vertices in camera space. The working view's ground grid and
// minimum footprint would leave very small mechanisms almost invisible.
function frame(model: THREE.Object3D, direction: [number, number, number]) {
  const camera = new THREE.OrthographicCamera();
  camera.position.set(...direction);
  camera.lookAt(0, 0, 0);
  camera.updateMatrixWorld();
  model.updateMatrixWorld(true);
  const bounds = new THREE.Box3();
  const vertex = new THREE.Vector3();
  model.traverseVisible(object => {
    if (!(object instanceof THREE.Mesh)) return;
    const transform = new THREE.Matrix4().multiplyMatrices(camera.matrixWorldInverse, object.matrixWorld);
    const positions = object.geometry.getAttribute('position');
    for (let i = 0; i < positions.count; i++) bounds.expandByPoint(vertex.fromBufferAttribute(positions, i).applyMatrix4(transform));
  });
  if (bounds.isEmpty()) throw new Error('no visible parts to draw');
  const center = bounds.getCenter(new THREE.Vector3());
  const size = bounds.getSize(new THREE.Vector3());
  const aspect = width / height;
  const halfHeight = 0.54 * Math.max(size.y, size.x / aspect);
  camera.left = center.x - halfHeight * aspect;
  camera.right = center.x + halfHeight * aspect;
  camera.top = center.y + halfHeight;
  camera.bottom = center.y - halfHeight;
  camera.translateZ(bounds.max.z + 1);
  camera.far = size.z + 2;
  camera.updateProjectionMatrix();
  return camera;
}

export async function drawThumbnails() {
  const points = await fetchProjectStartingPoints(location.origin);
  const session = new VehicleEditingSession(modelingServerCommandChannel(location.origin));
  await session.start(await fetchVehicleProjectsDirectory(location.origin), null);
  const renderer = new THREE.WebGLRenderer({ alpha: true, antialias: true });
  renderer.setSize(width, height);
  renderer.toneMapping = THREE.NeutralToneMapping;
  const palette = createModelPalette();
  const scene = new THREE.Scene();
  const sun = new THREE.DirectionalLight(0xffffff, 2.1);
  sun.position.set(-10, 30, -18);
  scene.add(sun, new THREE.HemisphereLight(0xffffff, 0xd5dbe1, 1.45));
  const images = new Map<string, string>();

  for (const startingPoint of points) {
    const { name, thumbnail } = startingPoint;
    if (images.has(thumbnail)) continue;
    let model: THREE.Object3D;
    let drawing: VehiclePreviewScene | undefined;
    if (name === 'empty_rail' || name === 'empty_road') {
      model = routeSymbol(name === 'empty_rail');
    } else {
      await session.open({ source: 'starting_point', startingPoint });
      const { preview, visualGeometry, failure, commandRefusal } = session.state;
      if (!preview || failure || commandRefusal) throw new Error(`${name}: ${failure ?? commandRefusal?.message ?? 'no preview'}`);
      drawing = new VehiclePreviewScene(preview, visualGeometry, palette);
      for (const { marks } of drawing.drawings) for (const mark of marks) mark.mesh.visible = false;
      model = drawing.root;
    }
    scene.add(model);
    renderer.render(scene, frame(model, views[name] ?? [0.8, 0.95, -1.2]));
    images.set(thumbnail, renderer.domElement.toDataURL().split(',')[1]!);
    scene.remove(model);
    drawing?.dispose();
  }
  palette.dispose();
  renderer.dispose();
  return [...images];
}
