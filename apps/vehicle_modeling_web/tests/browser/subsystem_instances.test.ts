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
  return { page, file };
}

async function save(page: Page) {
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByText('Unsaved changes', { exact: true }).waitFor({ state: 'hidden' });
}

test('renaming an instance moves its endpoints and picked objects; a renamed shared marker can be rebound', async (t) => {
  const { page, file } = await openTrain(t);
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

  await page.getByRole('searchbox').fill('front_coupler_mount');
  await page.locator('[data-element="fixed_frame:car_2/front_coupler_mount"] .row-label').click();
  await page.getByRole('button', { name: /Open definition/ }).click();
  const markerName = page.locator('[data-property="name"] input');
  await markerName.fill('new_front_mount');
  await markerName.press('Enter');
  await page.getByText('Unsaved changes', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Back to parent/ }).click();
  await page.getByRole('button', { name: /Save and return/ }).click();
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

test('a shared definition keeps its own edits and history while the parent keeps its draft and station overrides', async (t) => {
  const { page } = await openTrain(t);
  const selectBogie = async (car: string) => {
    await page.getByRole('searchbox').fill('front_bogie_frame');
    await page.locator(`[data-element="rigid_body:${car}/front_bogie_frame"] .row-label`).click();
    await page.locator('.selection-name').filter({ hasText: car + '/front_bogie_frame' }).waitFor();
  };
  await selectBogie('car_2');
  const station = page.locator('[data-property="initial_state.position_meters"] [data-component="0"] input');
  await station.fill('-15');
  await station.press('Enter');
  const dirty = page.getByText('Unsaved changes', { exact: true });
  await dirty.waitFor();
  const open = page.getByRole('button', { name: /Open definition/ });
  const back = page.getByRole('button', { name: /Back to parent/ });
  const undo = page.getByRole('button', { name: /Undo 撤销/ });
  const mass = page.locator('[data-property="mass_kilograms"] input');
  const leave = page.getByRole('dialog', { name: /Leave definition/ });
  await open.click();
  await mass.waitFor();
  assert.equal(await mass.inputValue(), '8900');
  assert.ok(await undo.isDisabled());
  await mass.fill('9000');
  await mass.press('Enter');
  await dirty.waitFor();
  await back.click();
  const keep = leave.getByRole('button', { name: /Keep editing/ });
  await leave.waitFor();
  for (const width of [1727, 480]) {
    await page.setViewportSize({ width, height: 880 });
    const dialogBox = await leave.boundingBox();
    const keepBox = await keep.boundingBox();
    assert.ok(dialogBox && keepBox && keepBox.x + keepBox.width <= dialogBox.x + dialogBox.width);
  }
  await page.setViewportSize({ width: 1727, height: 880 });
  await keep.click();
  assert.equal(await mass.inputValue(), '9000');
  await undo.click();
  await dirty.waitFor({ state: 'hidden' });
  assert.equal(await mass.inputValue(), '8900');
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await dirty.waitFor();
  await back.click();
  await leave.getByRole('button', { name: /Save and return/ }).click();
  await page.locator('.selection-name').filter({ hasText: 'car_2/front_bogie_frame' }).waitFor();
  await dirty.waitFor();
  for (const [car, expected] of [['car_1', 7.85], ['car_2', -15], ['car_3', -47.2 + 7.85]] as const) {
    await selectBogie(car);
    await page.locator('[data-property="mass_kilograms"]').getByText('9000', { exact: true }).waitFor();
    assert.equal(Number(await station.inputValue()), expected);
  }

  await open.click();
  await mass.fill('9100');
  await mass.press('Enter');
  await dirty.waitFor();
  await back.click();
  await leave.getByRole('button', { name: /Discard and return/ }).click();
  await page.locator('[data-property="mass_kilograms"]').getByText('9000', { exact: true }).waitFor();
  await undo.click();
  await dirty.waitFor({ state: 'hidden' });
  await selectBogie('car_2');
  assert.equal(Number(await station.inputValue()), -15.750000000000002);
});

test('a library definition can be copied once for all three direct instances and then edited', async (t) => {
  const browser = await modelingBrowser(t);
  const { page, directory } = browser;
  const library = join(bundledDataRoot, 'vehicle_library/gz18/subsystem.json');
  const original = await readFile(library);
  const file = await openThreeCarProject(browser);
  await pickMiddleBogie(page, 'car_2');
  await page.getByRole('button', { name: /Open definition/ }).click();
  await page.getByRole('button', { name: /Save as my definition/ }).waitFor();
  await page.locator('.read-only[data-property="mass_kilograms"]').waitFor();
  assert.equal(await page.locator('[data-property="mass_kilograms"] input').count(), 0);
  await page.getByRole('button', { name: /Save as my definition/ }).click();
  const dialog = page.getByRole('dialog', { name: /Save as my definition/ });
  await dialog.getByRole('textbox').fill('my-car');
  await dialog.getByRole('button', { name: 'Save 保存', exact: true }).click();
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.fill('9000');
  await mass.press('Enter');
  await page.getByText('Unsaved changes', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Back to parent/ }).click();
  await page.getByRole('button', { name: /Save and return/ }).click();
  await page.locator('.selection-name').filter({ hasText: 'car_2/front_bogie_frame' }).waitFor();
  await save(page);
  const root = await readJson(file);
  assert.deepEqual(root.model.subsystems.map((instance: { definition: unknown }) => instance.definition),
    Array(3).fill({ file: 'definitions/my-car.json' }));
  const copy = await readJson(join(directory, 'definitions/my-car.json'));
  const mechanics = await readJson(join(bundledDataRoot, 'vehicle_library/gz18/vehicle_definition.json'));
  assert.equal(copy.model.vehicle_definition.mechanical_definition_identifier, mechanics.mechanical_definition_identifier);
  assert.equal(copy.run, null);
  assert.deepEqual(await readFile(library), original);
});

test('copying an indirectly referenced library definition changes the document declaring that reference', async (t) => {
  const browser = await modelingBrowser(t);
  const { page, directory } = browser;
  const trainFile = await openThreeCarProject(browser);
  const train = await readJson(trainFile);
  await writeFile(join(directory, 'rail.json'), JSON.stringify(train.run));
  const ownerFile = join(directory, 'owner.json');
  await writeFile(ownerFile, JSON.stringify({ model: train.model, run: { file: 'rail.json' } }));
  const nested = structuredClone(train);
  nested.model.subsystems = [{ name: 'train', definition: { file: 'owner.json' }, initial_values: {} }];
  nested.model.vehicle_definition.point_to_point_hysteretic_springs = [];
  const rootFile = join(directory, 'nested.vehicle_project.json');
  await writeFile(rootFile, JSON.stringify(nested));
  const rootBytes = await readFile(rootFile);
  const library = join(bundledDataRoot, 'vehicle_library/gz18/subsystem.json');
  const libraryBytes = await readFile(library);
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'nested', exact: true }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await page.getByRole('searchbox').fill('front_bogie_frame');
  await page.locator('[data-element="rigid_body:train/car_2/front_bogie_frame"] .row-label').click();
  const open = page.getByRole('button', { name: /Open definition/ });
  const copy = page.getByRole('button', { name: /Save as my definition/ });
  await open.click();
  const owner = page.getByRole('button', { name: /Open .*owner|Open declaring/i });
  await owner.waitFor();
  assert.equal(await copy.count(), 0);
  await owner.click();
  await open.click();
  await copy.click();
  const dialog = page.getByRole('dialog', { name: /Save as my definition/ });
  await dialog.getByRole('textbox').fill('car-for-owner');
  await dialog.getByRole('button', { name: 'Save 保存', exact: true }).click();
  const back = page.getByRole('button', { name: /Back to parent/ });
  await copy.waitFor({ state: 'hidden' });
  await back.click();
  await page.getByText('Unsaved changes', { exact: true }).waitFor();
  await back.click();
  await page.getByRole('button', { name: /Save and return/ }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  const saved = await readJson(ownerFile);
  assert.deepEqual(saved.run, { file: 'rail.json' });
  assert.deepEqual(saved.model.subsystems.map((instance: { definition: unknown }) => instance.definition),
    Array(3).fill({ file: 'definitions/car-for-owner.json' }));
  assert.deepEqual(await readFile(rootFile), rootBytes);
  assert.deepEqual(await readFile(library), libraryBytes);
});
