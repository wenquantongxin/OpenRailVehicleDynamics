import assert from 'node:assert/strict';
import { writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page } from 'playwright-core';
import type { Mesh, MeshStandardMaterial } from 'three';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import type { RecordedScene } from '../../src/service/recorded_scene.ts';
import { modelingBrowser, observeRenderedScene, type RenderedCanvas } from './modeling_browser.ts';
import { readJson } from './three_car_fixture.ts';

// The original cube and the new sphere share a style. Read both materials
// from the canvas to check the editor and the recorded drawing independently.
async function expectPartColors(page: Page, canvas: string, sphereColor: string) {
  await page.waitForFunction(({ canvas, sphereColor }) => {
    const colors = new Map<string, string>();
    document.querySelector<RenderedCanvas>(canvas)?.view?.scene.traverseVisible(object => {
      const mesh = object as Mesh;
      const material = mesh.material as MeshStandardMaterial;
      if (mesh.isMesh && material.isMeshStandardMaterial) colors.set(mesh.geometry.type, material.color.getHexString());
    });
    return colors.get('BoxGeometry') === 'cbd2d8' && colors.get('SphereGeometry') === sphereColor;
  }, { canvas, sphereColor });
}

test('a swatch edits only its own part, and playback keeps the colour recorded for the run', async t => {
  const { page, directory, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  const doc = await readJson(join(bundledDataRoot, 'apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json'));
  doc.run.simulation.duration_nanoseconds = 50_000_000;
  const file = join(directory, 'colours.vehicle_project.json');
  await writeFile(file, JSON.stringify(doc));
  await page.goto(origin + '/?project=colours');
  await page.locator('[data-row="rigid_body:body"]').getByRole('button', { name: 'Open', exact: true }).click();
  await page.locator('[data-row="geometry:rigid_body:body"]').getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: 'Sphere 球', exact: true }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('ball');
  const grid = page.getByRole('radiogroup', { name: 'Color 颜色' });
  const choice = (name: string) => grid.getByRole('radio', { name, exact: true });
  const follows = 'Follow style 跟随样式', brick = 'Brick red 砖红', jade = 'Jade green 翡翠绿';
  assert.equal(await grid.getByRole('radio').count(), 25);
  assert.ok(await choice(follows).isChecked());
  const positions = await grid.getByRole('radio').evaluateAll(inputs => inputs.map(input => input.getBoundingClientRect().top));
  assert.deepEqual([...new Set(positions)].map(top => positions.filter(y => y === top).length), [8, 8, 8, 1]);
  await choice(brick).hover();
  await page.getByRole('tooltip').getByText(brick, { exact: true }).waitFor();
  await choice(brick).check();
  await choice(brick).press('ArrowRight');
  await page.getByRole('tooltip').getByText('Burnt orange 焦橙', { exact: true }).waitFor();
  await choice(brick).check();
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText('ball', { exact: true }).waitFor();
  await grid.getByRole('radio', { name: brick, checked: true }).waitFor();
  await choice(brick).press('ArrowRight');
  await grid.getByRole('radio', { name: 'Burnt orange 焦橙', checked: true, disabled: false }).waitFor();
  assert.ok(await choice('Burnt orange 焦橙').evaluate(input => input === document.activeElement));
  await choice(jade).check();
  await choice(follows).check();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: /Unsaved changes/ }).waitFor({ state: 'hidden' });
  assert.ok((await readJson(file)).model.visual_definition.parts.every((p: object) => !('color' in p)));
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await grid.getByRole('radio', { name: jade, checked: true }).waitFor();
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await grid.getByRole('radio', { name: follows, checked: true }).waitFor();
  await page.getByRole('button', { name: 'RGB…' }).click();
  const dialog = page.getByRole('dialog', { name: 'RGB color' });
  await dialog.getByLabel('R', { exact: true }).fill('24');
  await dialog.getByLabel('G', { exact: true }).fill('144');
  await dialog.getByLabel('B', { exact: true }).fill('164');
  await dialog.getByRole('button', { name: 'Apply 应用' }).click();
  const canvas = '.viewport canvas';
  await page.locator(canvas).click({ position: { x: 15, y: 80 } });
  await expectPartColors(page, canvas, '1890a4');

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Compute 计算' }).click();
  const results = job.getByRole('button', { name: 'View results 查看结果' });
  await results.waitFor();
  await page.locator('[data-row="visual_sphere:ball"] .row-label').click();
  await choice(brick).check();
  await page.locator(canvas).click({ position: { x: 15, y: 80 } });
  await expectPartColors(page, canvas, 'b54133');
  const readScene = page.waitForResponse(response => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'read_scene');
  await results.click();
  const { result } = await (await readScene).json() as { result: RecordedScene };
  const parts = result.assets.visual_definition!.parts;
  assert.deepEqual(parts.map(p => [p.name, 'color' in p ? p.color : null]), [['body_cube', null], ['ball', '#1890A4']]);
  await expectPartColors(page, '.recorded-scene-viewport canvas', '1890a4');
});
