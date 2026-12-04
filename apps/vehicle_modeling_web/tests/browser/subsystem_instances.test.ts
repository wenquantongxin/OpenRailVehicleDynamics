import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';
import { openThreeCarProject, pickMiddleBogie, readJson } from './three_car_fixture.ts';

async function openTrain(t: TestContext) {
  const { page, origin, directory } = await modelingBrowser(t);
  const library = join(bundledDataRoot, 'vehicle_library/gz18');
  const shared = await readJson(join(library, 'subsystem.json'));
  const mechanics = join(directory, 'mechanics.json');
  await writeFile(mechanics, await readFile(join(library, shared.model.vehicle_definition.file)));
  shared.model.vehicle_definition = { file: 'mechanics.json' };
  for (const ref of [shared.model.visual_definition, shared.model.initial_state.from_resolved_startup,
    shared.model.contact_declaration.from_contact_record]) {
    ref.data_file = 'vehicle_library/gz18/' + ref.file;
    delete ref.file;
  }
  await writeFile(join(directory, 'shared.json'), JSON.stringify(shared));
  const file = await openThreeCarProject({ page, origin, directory }, { file: 'shared.json' });
  await page.locator('[data-row="subsystems"] .row-label').click();
  return { page, file, mechanics };
}

async function save(page: Page) {
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByText('Unsaved changes', { exact: true }).waitFor({ state: 'hidden' });
}

test('renaming an instance moves its endpoints and picked objects; a renamed shared marker can be rebound', async (t) => {
  const { page, file, mechanics } = await openTrain(t);
  await page.locator('[data-subject="instance/car_2"] .row-label').click();
  const name = page.locator('[data-property="name"] input');
  await name.fill('middle');
  await name.press('Enter');
  await page.locator('[data-subject="instance/middle"] [aria-current="true"]').waitFor();
  await save(page);
  const couplers = (await readJson(file)).model.vehicle_definition.point_to_point_hysteretic_springs;
  assert.equal(couplers[0].opposite_frame_name, 'middle/front_coupler_mount');
  assert.equal(couplers[1].reference_frame_name, 'middle/rear_coupler_mount');

  await pickMiddleBogie(page, 'middle');
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator('[data-element="rigid_body:car_2/front_bogie_frame"] [aria-current="true"]').waitFor();
  await page.locator('.selection-name').filter({ hasText: 'car_2/front_bogie_frame' }).waitFor();
  await save(page);
  const restored = (await readJson(file)).model.vehicle_definition.point_to_point_hysteretic_springs;
  assert.equal(restored[0].opposite_frame_name, 'car_2/front_coupler_mount');
  assert.equal(restored[1].reference_frame_name, 'car_2/rear_coupler_mount');

  const model = await readJson(mechanics);
  model.fixed_frames.find((marker: { name: string }) => marker.name === 'front_coupler_mount').name = 'new_front_mount';
  await writeFile(mechanics, JSON.stringify(model));
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  for (const [force, car] of [['coupler_12', 'car_2'], ['coupler_23', 'car_3']]) {
    await page.getByRole('button', { name: /Check failed/ }).waitFor();
    const messages = await openMessages(page);
    const missing = messages.getByRole('listitem').filter({ hasText: force });
    assert.ok((await missing.innerText()).includes(car + '/front_coupler_mount'));
    await missing.getByRole('button').click();
    await page.locator('.selection-name').filter({ hasText: force }).waitFor();
    const endpoint = page.locator('[data-property="opposite_frame_name"]');
    const field = endpoint.locator('input:focus');
    await field.fill(car + '/new_front_mount');
    await endpoint.getByRole('option').filter({ hasText: car + '/new_front_mount' }).click();
  }
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await save(page);

  const draft = await readJson(file);
  draft.model.subsystems[1].initial_values.free_bodies.push({ target: 'old.bogie', position_meters: { x: 12 } });
  await writeFile(file, JSON.stringify(draft));
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  await page.getByRole('button', { name: /Check failed/ }).waitFor();
  const missing = (await openMessages(page)).getByRole('listitem').filter({ hasText: 'old.bogie' });
  await missing.getByRole('button').click();
  const overrides = page.locator('[data-property="initial_values"]:focus');
  await overrides.getByText('old.bogie', { exact: false }).first().waitFor();
  await overrides.getByRole('button', { name: /Clear override/ }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
});

test('adding a library instance, removing a connected instance and undoing restores both couplers', async (t) => {
  const { page, file } = await openTrain(t);
  await page.getByRole('button', { name: 'Add instance 添加实例' }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByLabel('Name 名称').fill('spare');
  await dialog.getByLabel('Source 来源').selectOption('library');
  const definition = 'vehicle_library/gz18/subsystem.json';
  await dialog.getByLabel('Definition 定义').selectOption(definition);
  await dialog.getByRole('button', { name: 'Add 添加' }).click();
  await page.locator('[data-subject="instance/spare"] [aria-current="true"]').waitFor();
  await save(page);
  const added = (await readJson(file)).model;
  assert.deepEqual(added.subsystems.at(-1), { name: 'spare', definition: { data_file: definition }, initial_values: {} });

  await page.locator('[data-subject="instance/car_2"] .row-label').click();
  await page.getByRole('button', { name: /Remove 删除/ }).click();
  const removal = page.getByRole('alertdialog');
  await removal.waitFor();
  assert.deepEqual(await removal.locator('.removed-name').allTextContents(), ['coupler_12', 'coupler_23']);
  await removal.getByRole('button', { name: /Remove all 3/ }).click();
  await page.locator('[data-subject="instance/car_2"]').waitFor({ state: 'detached' });
  await save(page);
  const removed = (await readJson(file)).model;
  assert.deepEqual(removed.subsystems.map((car: { name: string }) => car.name), ['car_1', 'car_3', 'spare']);
  assert.deepEqual(removed.vehicle_definition.point_to_point_hysteretic_springs, []);

  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator('[data-subject="instance/car_2"]').waitFor();
  await save(page);
  assert.deepEqual((await readJson(file)).model, added);
});
