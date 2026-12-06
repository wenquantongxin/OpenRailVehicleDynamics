import assert from 'node:assert/strict';
import { writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, observeRenderedScene, type RenderedCanvas } from './modeling_browser.ts';
import { readJson } from './three_car_fixture.ts';

async function expectCenterOfMass(page: Page, x: number | null) {
  await page.waitForFunction((x) => {
    const view = document.querySelector<RenderedCanvas>('.viewport canvas')?.view;
    if (!view) return false;
    const positions: number[][] = [];
    view.scene.traverseVisible((object) => {
      if (object.name === 'center-of-mass') positions.push(object.getWorldPosition(object.position.clone()).toArray());
    });
    if (x === null) return positions.length === 0;
    return positions.length === 1 && positions[0]!.every((value, axis) => Math.abs(value - (axis === 0 ? x : 0)) < 1e-7);
  }, x);
}

// Sample the composited canvas at the expected physical point, including any opaque part in front of it.
async function expectPaintedRing(page: Page, x: number) {
  const clip = await page.locator('.viewport canvas').evaluate((element, x) => {
    const { camera } = (element as RenderedCanvas).view;
    const p = camera.position.clone().set(x, 0, 0).project(camera);
    const rect = element.getBoundingClientRect();
    return { x: Math.round(rect.x + (p.x + 1) * rect.width / 2) - 8,
      y: Math.round(rect.y + (1 - p.y) * rect.height / 2) - 8, width: 16, height: 16 };
  }, x);
  const pixels = (await page.screenshot({ clip })).toString('base64');
  const { yellow, dark } = await page.evaluate(async (pixels) => {
    const image = new Image();
    image.src = 'data:image/png;base64,' + pixels;
    await image.decode();
    const ctx = new OffscreenCanvas(16, 16).getContext('2d')!;
    ctx.drawImage(image, 0, 0, 16, 16);
    const { data } = ctx.getImageData(0, 0, 16, 16);
    let yellow = 0, dark = 0;
    for (let i = 0; i < data.length; i += 4) {
      const r = data[i]!, g = data[i + 1]!, b = data[i + 2]!;
      if (r > 160 && g > 120 && b < 90) ++yellow;
      if (Math.max(r, g, b) < 75) ++dark;
    }
    return { yellow, dark };
  }, pixels);
  assert.ok(yellow > 20 && dark > 20, `expected the black/yellow ring at x=${x} m, found ${dark} dark and ${yellow} yellow pixels`);
}

test('the selected hinged body shows its centre of mass at the pivot until its mass offset is edited', async (t) => {
  const { page, directory, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  await page.setViewportSize({ width: 1000, height: 810 });
  const doc = await readJson(join(bundledDataRoot, 'tools/vehicle_modeling_service/project_templates/single_body.vehicle_project.json'));
  const { vehicle_definition, initial_state, visual_definition } = doc.model;
  vehicle_definition.rigid_bodies[0].moves_freely_in_world = false;
  vehicle_definition.revolute_joints = [{ name: 'hinge', parent_frame_name: 'world', child_frame_name: 'body',
    axis_in_parent_frame: { x: 0, y: 1, z: 0 }, damping_newton_metre_seconds_per_radian: 0.1 }];
  initial_state.free_bodies = [];
  initial_state.revolute_joints = [{ joint_name: 'hinge', position_radians: 0, angular_rate_radians_per_second: 0 }];
  visual_definition.parts = [{ name: 'rod', body_name: 'body', shape: 'cylinder', appearance: 'structure',
    start_in_body_frame_meters: [0, 0, 0], end_in_body_frame_meters: [2, 0, 0], radius_meters: 0.15 }];
  await writeFile(join(directory, 'pendulum.vehicle_project.json'), JSON.stringify(doc));
  await page.goto(origin + '/?project=pendulum');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  const body = page.locator('[data-row="rigid_body:body"]');
  await body.locator('.row-label').click();
  const toggle = page.getByRole('button', { name: 'Center of mass 质心', exact: true });
  assert.equal(await toggle.getAttribute('aria-pressed'), 'false');
  await expectCenterOfMass(page, null);
  await toggle.click();
  await expectCenterOfMass(page, 0);
  await expectPaintedRing(page, 0);

  const offsetX = page.locator('[data-property="center_of_mass_in_body_frame_meters"] input').first();
  await offsetX.fill('1');
  await offsetX.press('Enter');
  await expectCenterOfMass(page, 1);
  for (const name of ['Solid 实体', 'X-ray 透视', 'Hidden 隐藏']) {
    await page.getByRole('radio', { name, exact: true }).click();
    await expectPaintedRing(page, 1);
  }
  await page.getByRole('button', { name: 'Undo 撤销', exact: true }).click();
  await expectCenterOfMass(page, 0);
  await page.getByRole('button', { name: 'Redo 重做', exact: true }).click();
  await expectCenterOfMass(page, 1);

  // The shape can move without moving the body's mass.
  await page.getByRole('searchbox').fill('rod');
  await page.locator('[data-row="visual_cylinder:rod"] .row-label').click();
  await expectCenterOfMass(page, null);
  const endX = page.locator('[data-property="end_in_body_frame_meters"] input').first();
  await endX.fill('3');
  await endX.press('Enter');
  await page.getByRole('searchbox').fill('');
  await body.locator('.row-label').click();
  await expectCenterOfMass(page, 1);
  await page.locator('.viewport canvas').click({ position: { x: 15, y: 80 } });
  await expectCenterOfMass(page, null);
  assert.equal(await toggle.getAttribute('aria-pressed'), 'true');
});
