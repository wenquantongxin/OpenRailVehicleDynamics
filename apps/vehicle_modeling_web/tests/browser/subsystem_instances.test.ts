import assert from 'node:assert/strict';
import { cp, readFile, rename, writeFile } from 'node:fs/promises';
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
    shared.model.wheel_rail_contact_declaration.from_contact_record]) {
    ref.data_file = 'vehicle_library/gz18/' + ref.file;
    delete ref.file;
  }
  await writeFile(join(directory, 'shared.json'), JSON.stringify(shared));
  const file = await openThreeCarProject({ page, origin, directory }, { file: 'shared.json' });
  await page.locator('[data-row="subsystems"] .row-label').click();
  return { page, file, directory };
}

async function save(page: Page) {
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor({ state: 'hidden' });
}

test('rename a nested mount and instance, follow their links, and undo a connected removal', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const root = await readJson(join(bundledDataRoot, 'tools/vehicle_modeling_service/project_templates/empty_rail.vehicle_project.json'));
  root.run = await readJson(join(bundledDataRoot, 'tests/vehicle_project/subsystems/rail_run.json'));
  root.model.subsystems.push({ name: 'train', initial_values: {},
    definition: { data_file: 'vehicle_library/gz18/consists/three_car.json' } });
  const file = join(directory, 'nested.vehicle_project.json');
  await writeFile(file, JSON.stringify(root));
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  await page.getByRole('button', { name: 'nested', exact: true }).click();
  const treeFilter = page.getByRole('searchbox');
  const node = (subject: string) => page.locator(`[data-subject="${subject}"] .row-label`);
  const renameSelected = async (name: string) => {
    const field = page.locator('[data-property="name"] input');
    await field.fill(name);
    await field.press('Enter');
  };
  const selected = (address: string) => page.locator('.selection-name').filter({ hasText: address });
  await treeFilter.fill('front_coupler_mount');
  await page.locator('[data-element="fixed_frame:train/car_2/front_coupler_mount"] .row-label').click();
  await renameSelected('mount.front');
  await selected('train/car_2/mount.front').waitFor();
  await treeFilter.fill('coupler_12');
  await page.locator('[data-element="point_to_point_hysteretic_spring:train/coupler_12"] .row-label').click();
  await page.locator('[data-property="opposite_frame_name"] input[value="car_2/mount.front"]').waitFor();
  await treeFilter.fill('car_2');
  await node('instance/train/car_2').click();
  await selected('train/car_2').waitFor();
  await page.locator('[data-property="name"] input[value="car_2"]').waitFor();
  await renameSelected('middle');
  await selected('train/middle').waitFor();
  await treeFilter.fill('');
  await save(page);
  const model = async () => (await readJson(file)).model.subsystems[0].model;
  const couplers = (await model()).vehicle_definition.point_to_point_hysteretic_springs;
  assert.equal(couplers[0].opposite_frame_name, 'middle/mount.front');
  assert.equal(couplers[1].reference_frame_name, 'middle/rear_coupler_mount');
  await pickMiddleBogie(page, 'train/middle');
  const undo = page.getByRole('button', { name: /Undo 撤销/ });
  await undo.click();
  await selected('train/car_2/front_bogie_frame').waitFor();
  await page.locator('[data-element="rigid_body:train/car_2/front_bogie_frame"] [aria-current="true"]').waitFor();
  await save(page);
  const beforeRemoval = await model();
  await node('instance/train/car_2').click();
  await page.locator('[data-property="name"] input[value="car_2"]').waitFor();
  const remove = page.getByRole('button', { name: /Remove 删除/ });
  await remove.click();
  const dialog = page.getByRole('alertdialog');
  await dialog.waitFor();
  assert.deepEqual(await dialog.locator('.removed-name').allTextContents(), ['train/coupler_12', 'train/coupler_23']);
  await dialog.getByRole('button', { name: /Cancel/ }).click();
  await selected('train/car_2').waitFor();
  assert.equal(await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).count(), 0);
  await remove.click();
  await dialog.getByRole('button', { name: /Remove all 3/ }).click();
  await node('instance/train/car_2').waitFor({ state: 'detached' });
  await save(page);
  const removed = await model();
  assert.deepEqual(removed.subsystems.map((car: { name: string }) => car.name), ['car_1', 'car_3']);
  assert.deepEqual(removed.vehicle_definition.point_to_point_hysteretic_springs, []);
  await undo.click();
  await selected('train/car_2').waitFor();
  await save(page);
  assert.deepEqual(await model(), beforeRemoval);
});

test('renaming an instance updates its endpoints and picked objects; a missing endpoint can be repaired', async (t) => {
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

  const draft = await readJson(file);
  draft.model.vehicle_definition.point_to_point_hysteretic_springs[0].opposite_frame_name = 'car_2/missing_mount';
  await writeFile(file, JSON.stringify(draft));
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  await page.getByRole('button', { name: /Check failed/ }).waitFor();
  const missing = (await openMessages(page)).getByRole('listitem').filter({ hasText: 'coupler_12' });
  assert.ok((await missing.innerText()).includes('car_2/missing_mount'));
  await missing.getByRole('button').click();
  const endpoint = page.locator('[data-property="opposite_frame_name"]');
  await endpoint.locator('input:focus').fill('car_2/front_coupler_mount');
  await endpoint.getByRole('option').filter({ hasText: 'car_2/front_coupler_mount' }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();

  await page.getByRole('searchbox').fill('front_left_air_spring');
  await page.locator('[data-element="translational_spring_damper:car_2/front_left_air_spring"] .row-label').click();
  await page.locator('.selection-name').filter({ hasText: 'car_2/front_left_air_spring' }).waitFor();
  const local = page.locator('[data-property="reference_frame_name"]');
  const attachment = 'rear_left_air_spring_bogie_side_attachment';
  await local.locator('input').fill(attachment);
  const candidates = local.getByRole('option');
  await candidates.filter({ hasText: attachment }).waitFor();
  assert.equal(await candidates.count(), 1);
  await candidates.click();
  await save(page);
  const attachments = (await readJson(file)).model.subsystems.map((instance: { model: {
    vehicle_definition: { translational_spring_dampers: { name: string; reference_frame_name: string }[] } } }) =>
    instance.model.vehicle_definition.translational_spring_dampers.find((spring) => spring.name === 'front_left_air_spring')!.reference_frame_name);
  assert.deepEqual(attachments, ['front_left_air_spring_bogie_side_attachment', attachment, 'front_left_air_spring_bogie_side_attachment']);
});

test('adding an example instance, removing a connected instance and undoing restores both couplers', async (t) => {
  const { page, file } = await openTrain(t);
  await page.locator('[data-row="subsystems"]').getByRole('button', { name: 'Add instance 添加实例' }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByLabel('Name 名称').fill('spare');
  await dialog.getByLabel('Source 来源').selectOption('example');
  await dialog.getByLabel('Definition 定义').selectOption({ label: 'Bogie vehicle with rigid wheelsets 刚性轮对转向架车辆' });
  await dialog.getByRole('button', { name: 'Add 添加' }).click();
  await page.locator('[data-subject="instance/spare"] [aria-current="true"]').waitFor();
  await save(page);
  const added = (await readJson(file)).model;
  assert.deepEqual(Object.keys(added.subsystems.at(-1)).sort(), ['model', 'name']);
  assert.equal(added.subsystems.at(-1).name, 'spare');
  assert.deepEqual(added.subsystems.at(-1).model.vehicle_definition, added.subsystems[0].model.vehicle_definition);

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

test('editing a picked body changes the middle car alone, including after reopening without its source', async (t) => {
  const { page, file, directory } = await openTrain(t);
  await pickMiddleBogie(page, 'car_2');
  const mass = page.locator('[data-property="mass_kilograms"] input');
  assert.equal(await mass.inputValue(), '8900');
  await mass.fill('9000');
  await mass.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  await rename(join(directory, 'shared.json'), join(directory, 'moved.json'));
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator('[data-property="mass_kilograms"] input[value="8900"]').waitFor();
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await page.locator('[data-property="mass_kilograms"] input[value="9000"]').waitFor();
  await save(page);
  const saved = await readJson(file);
  const bogieMasses = (model: typeof saved.model) => model.subsystems.map((car: { model: {
    vehicle_definition: { rigid_bodies: { name: string; mass_kilograms: number }[] } } }) =>
    car.model.vehicle_definition.rigid_bodies.find((body) => body.name === 'front_bogie_frame')!.mass_kilograms);
  assert.deepEqual(bogieMasses(saved.model), [8900, 9000, 8900]);
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await page.getByRole('searchbox').fill('front_bogie_frame');
  for (const [car, kg] of [['car_1', '8900'], ['car_2', '9000'], ['car_3', '8900']]) {
    await page.locator(`[data-element="rigid_body:${car}/front_bogie_frame"] .row-label`).click();
    await page.locator('.selection-name').filter({ hasText: car + '/front_bogie_frame' }).waitFor();
    assert.equal(await mass.inputValue(), kg);
  }
  await page.getByRole('button', { name: /Save as/ }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByRole('textbox').fill('train_copy');
  await dialog.getByRole('button', { name: 'Save 保存' }).click();
  await dialog.waitFor({ state: 'detached' });
  assert.deepEqual(bogieMasses((await readJson(join(directory, 'train_copy.vehicle_project.json'))).model), [8900, 9000, 8900]);

  const source = join(directory, 'shared.json');
  await rename(join(directory, 'moved.json'), source);
  const mechanics = join(directory, 'mechanics.json');
  const revised = await readJson(mechanics);
  revised.rigid_bodies.find((body: { name: string }) => body.name === 'front_bogie_frame').mass_kilograms = 8950;
  await writeFile(mechanics, JSON.stringify(revised));
  await page.getByRole('searchbox').fill('');
  await page.locator('[data-row="subsystems"]').getByRole('button', { name: 'Add instance 添加实例' }).click();
  const add = page.getByRole('dialog', { name: 'Add instance' });
  await add.getByLabel('Name 名称').fill('fourth');
  await add.getByLabel('Source 来源').selectOption('file');
  await add.getByLabel('Definition 定义').fill(source);
  await add.getByRole('button', { name: 'Add 添加' }).click();
  await add.waitFor({ state: 'detached' });
  await save(page);
  assert.deepEqual(bogieMasses((await readJson(join(directory, 'train_copy.vehicle_project.json'))).model), [8900, 9000, 8900, 8950]);
});

test('opening a source manifest and changing one station retains its three references', async (t) => {
  const { page, directory, origin } = await modelingBrowser(t);
  const example = join(directory, 'gz18');
  await cp(join(bundledDataRoot, 'vehicle_library/gz18'), example, {
    recursive: true, filter: (entry) => !entry.endsWith('/reference_models'),
  });
  const file = join(example, 'consists/three_car.json');
  const manifest = await readJson(file);
  await page.goto(origin);
  await page.getByLabel(/File on server/).fill(file);
  await page.getByRole('button', { name: 'Open file 打开文件' }).click();
  await page.getByRole('searchbox').fill('front_bogie_frame');
  await page.locator('[data-element="rigid_body:car_2/front_bogie_frame"] .row-label').click();
  const station = page.locator('[data-property="initial_state.position_meters"] input').first();
  assert.equal(await station.inputValue(), '-15.750000000000002');
  await station.fill('-15');
  await station.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  await save(page);
  const expected = structuredClone(manifest);
  const bogie = expected.model.subsystems[1].initial_values.free_bodies.find((body: { target: string }) => body.target === 'front_bogie_frame');
  bogie.position_meters.x = -15;
  assert.deepEqual(await readJson(file), expected);

  const listed = join(directory, 'my_train.vehicle_project.json');
  for (const car of expected.model.subsystems) car.definition.file = 'gz18/subsystem.json';
  await writeFile(listed, JSON.stringify(expected));
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'my_train', exact: true }).click();
  await page.getByRole('searchbox').fill('front_bogie_frame');
  await page.locator('[data-element="rigid_body:car_2/front_bogie_frame"] .row-label').click();
  await station.fill('-14');
  await station.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  await save(page);
  bogie.position_meters.x = -14;
  assert.deepEqual(await readJson(listed), expected);
});
