import assert from 'node:assert/strict';
import { writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';
import type { Camera, Scene } from 'three';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import type { RecordedScene } from '../../src/service/recorded_scene.ts';
import { modelingBrowser } from './modeling_browser.ts';
import { readJson } from './three_car_fixture.ts';

type RenderedCanvas = HTMLCanvasElement & { view: { scene: Scene; camera: Camera } };
const anchors = [{ name: 'one', x: -0.75 }, { name: 'two', x: 0.75 }];
const initialAngle = Math.PI / 4;

async function openRotors(t: TestContext) {
  const { page, directory, origin } = await modelingBrowser(t);
  // Observe the actual rendered scene and camera using Three's devtools event.
  await page.addInitScript(() => {
    const devtools = new EventTarget();
    Object.assign(window, { __THREE_DEVTOOLS__: devtools });
    devtools.addEventListener('observe', (event) => {
      const scene = (event as CustomEvent<Scene>).detail;
      if (scene.isScene) {
        scene.onAfterRender = (renderer, scene, camera) => {
          if (renderer.getRenderTarget() === null) Object.assign(renderer.domElement, { view: { scene, camera } });
        };
      }
    });
  });
  const doc = await readJson(join(bundledDataRoot, 'tools/vehicle_modeling_service/project_templates/single_body.vehicle_project.json'));
  doc.model.subsystems = anchors.map(({ name, x }) => {
    const model = structuredClone(doc.model);
    const mechanics = model.vehicle_definition;
    mechanics.rigid_bodies[0].moves_freely_in_world = false;
    mechanics.fixed_frames = [
      { name: 'pivot', body_name: 'world', position_in_body_frame_meters: { x, y: 0, z: -0.5 },
        rotation_in_body_frame: { form: 'matrix_rows', rows: [{ x: 0, y: 0, z: -1 }, { x: 0, y: 1, z: 0 }, { x: 1, y: 0, z: 0 }] } },
      { name: 'mount', body_name: 'body', position_in_body_frame_meters: { x: 0, y: 0.25, z: 0 }, rotation_in_body_frame: { form: 'aligned_with_body' } },
    ];
    mechanics.revolute_joints = [{ name: 'hinge', parent_frame_name: 'pivot', child_frame_name: 'mount',
      axis_in_parent_frame: { x: 1, y: 0, z: 0 }, damping_newton_metre_seconds_per_radian: 0 }];
    model.initial_state.free_bodies = [];
    model.initial_state.revolute_joints = [{ joint_name: 'hinge', position_radians: initialAngle, angular_rate_radians_per_second: 1 }];
    model.visual_definition.parts[0].size_meters = [0.15, 0.35, 0.15];
    return { name, model };
  });
  doc.model.vehicle_definition.rigid_bodies = [];
  doc.model.initial_state.free_bodies = [];
  doc.model.visual_definition = null;
  doc.run.simulation.frame_period_nanoseconds = 500_000_000;
  await writeFile(join(directory, 'rotors.vehicle_project.json'), JSON.stringify(doc));
  await page.goto(`${origin}/?project=rotors`);
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  return page;
}

test('picking an exposed marker axis beside a concentric joint selects only that instance’s marker', async (t) => {
  const page = await openRotors(t);
  await page.getByRole('radio', { name: /Hidden/ }).click();
  await page.getByRole('button', { name: /Frames 坐标系/ }).click();
  await page.getByRole('button', { name: /Plan 俯视/ }).click();
  const canvas = page.locator('.viewport canvas');
  for (const { name, x } of anchors) {
    // Switching views and opening the first marker's properties can both change the projection.
    await page.waitForFunction(async (element) => {
      const { camera } = (element as RenderedCanvas).view;
      const viewProjection = () => camera.projectionMatrix.clone().multiply(camera.matrixWorldInverse);
      const nextFrame = () => new Promise<number>(requestAnimationFrame);
      await nextFrame();
      const previous = viewProjection();
      await nextFrame();
      return previous.equals(viewProjection());
    }, await canvas.elementHandle());
    // The blue shaft extends towards world -X. The joint and both marker centres are at x.
    const { position, width, height } = await canvas.evaluate((element, x) => {
      const { camera } = (element as RenderedCanvas).view;
      const p = camera.position.clone().set(x - 0.2, 0.5, 0).project(camera);
      const { clientWidth: width, clientHeight: height } = element;
      return { position: { x: (p.x + 1) * width / 2, y: (1 - p.y) * height / 2 }, width, height };
    }, x);
    const address = name + '/pivot';
    assert.ok(position.x >= 0 && position.x < width && position.y >= 0 && position.y < height,
      `${address} axis projected to (${position.x}, ${position.y}) outside the ${width} × ${height} canvas`);
    await canvas.click({ position });
    await page.locator(`[data-element="fixed_frame:${address}"] [aria-current="true"]`).waitFor();
    assert.equal(await page.locator('.tree-row [aria-current="true"]').count(), 1);
    assert.equal(await page.locator('.selection-name').innerText(), address);
  }
});

test('recorded world markers stay fixed as the offset bodies turn in the first, middle and last frames', async (t) => {
  const page = await openRotors(t);
  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  const sceneReply = page.waitForResponse((response) => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'read_scene');
  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  const recorded: RecordedScene = (await (await sceneReply).json()).result;
  assert.deepEqual(recorded.assets.world_markers?.map((marker) => marker.name), anchors.map(({ name }) => name + '/pivot'));
  assert.equal(recorded.frame_count, 3);
  const jump = page.getByRole('spinbutton', { name: /Jump to time/ });
  const canvas = page.locator('.recorded-scene-viewport canvas');
  const near = (actual: number, expected: number) => assert.ok(Math.abs(actual - expected) < 1e-6, `${actual} vs ${expected}`);
  for (const time of [0, 0.5, 1]) {
    await jump.fill(String(time));
    await jump.press('Enter');
    await page.getByLabel('Frame time (s) 帧时刻 (s)').getByText(`${time} s`, { exact: true }).waitFor();
    const poses = await canvas.evaluate(async (element, anchors) => {
      await new Promise<void>((done) => requestAnimationFrame(() => requestAnimationFrame(() => done())));
      const { scene } = (element as RenderedCanvas).view;
      return anchors.map(({ name }) => {
        const marker = scene.getObjectByName(name + '/pivot')!;
        const body = scene.getObjectByName(name + '.body')!;
        const relative = marker.matrixWorld.clone().invert().multiply(body.matrixWorld);
        const visibleParts: string[] = [];
        marker.traverseVisible((part) => { if (part !== marker) visibleParts.push(part.type); });
        return { world: marker.matrixWorld.toArray(), relative: relative.toArray(), visibleParts };
      });
    }, anchors);
    poses.forEach(({ world, relative, visibleParts }, i) => {
      assert.deepEqual(visibleParts, ['Mesh', 'LineSegments']);
      // Three's Y is up. The recorded marker has local X down, Y along Three's Z, and Z along -X.
      const expected = [0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, anchors[i]!.x, 0.5, 0, 1];
      world.forEach((value, j) => near(value, expected[j]!));
      const angle = initialAngle + time;
      near(relative[5]!, Math.cos(angle));
      near(relative[6]!, Math.sin(angle));
      near(relative[13]!, -0.25 * Math.cos(angle));
      near(relative[14]!, -0.25 * Math.sin(angle));
    });
  }
});
