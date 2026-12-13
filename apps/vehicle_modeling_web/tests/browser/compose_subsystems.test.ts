import assert from 'node:assert/strict';
import { writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';
import { pickMiddleBogie, readJson } from './three_car_fixture.ts';

async function addFromExample(page: Page, name: string, example: string, row = 'subsystems') {
  await page.locator(`[data-row="${row}"]`).getByRole('button', { name: 'Add instance 添加实例' }).click();
  const form = page.getByRole('dialog', { name: 'Add instance' });
  await form.getByLabel('Name 名称').fill(name);
  await form.getByLabel('Source 来源').selectOption('example');
  await form.getByLabel('Definition 定义').selectOption({ label: example });
  await form.getByRole('button', { name: 'Add 添加' }).click();
  return form;
}

async function setStation(page: Page, instance: string, target: string, meters: number) {
  const address = instance + '/' + target;
  await page.getByRole('searchbox').fill(target);
  await page.locator(`[data-element="rigid_body:${address}"] .row-label`).click();
  await page.locator('.selection-name').filter({ hasText: address }).waitFor();
  const input = page.locator('[data-property="initial_state.position_meters"] input').first();
  if (Number(await input.inputValue()) !== meters) {
    const changed = page.waitForResponse((response) => response.url().endsWith('/api/command') &&
      response.request().postDataJSON().command === 'set_property');
    await input.fill(String(meters));
    await input.press('Enter');
    assert.ok((await (await changed).json()).ok);
  }
  assert.equal(Number(await input.inputValue()), meters);
}

async function addCoupler(page: Page, coupler: Record<string, number | string>, row = 'force_elements') {
  await page.locator(`[data-row="${row}"]`).getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Point-to-point hysteretic spring/ }).click();
  const form = page.locator('form.creation-form');
  for (const [name, value] of Object.entries(coupler)) {
    const property = form.locator(`[data-property="${name}"]`);
    await property.locator('input').fill(String(value));
    if (name === 'reference_frame_name' || name === 'opposite_frame_name')
      await property.getByRole('option').filter({ hasText: String(value) }).click();
  }
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').filter({ hasText: String(coupler.name) }).waitFor();
}

test('compose three cars and their couplers in an empty rail project, run and play their results', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  const empty = page.getByRole('button', { name: /Empty rail project/ });
  await empty.waitFor();
  await page.getByRole('button', { name: /Single rigid body/ }).click();
  await page.locator('[data-element="rigid_body:body"]').waitFor();
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await empty.click();
  await page.locator('header .edited-name').filter({ hasText: 'empty_rail' }).waitFor();
  assert.equal(await page.locator('[data-element^="rigid_body:"]').count(), 0);

  const recipe = (await readJson(join(bundledDataRoot, 'vehicle_library/gz18/consists/three_car.json'))).model;
  const cars: { name: string; initial_values: { free_bodies: { target: string; position_meters: { x: number } }[] } }[] = recipe.subsystems;
  for (const car of cars) {
    const form = await addFromExample(page, car.name, 'Bogie vehicle with rigid wheelsets 刚性轮对转向架车辆');
    await form.waitFor({ state: 'detached' });
    if (car === cars[0]) {
      await page.getByRole('status').filter({ hasText: /共用轮轨设置/ }).waitFor();
      const canvas = page.locator('canvas');
      const bounds = await canvas.boundingBox();
      assert.ok(bounds);
      await canvas.hover({ position: { x: bounds.width / 2, y: bounds.height * 0.45 } });
      await page.locator('.hover-label:visible').filter({ hasText: 'Rigid body · car_1/carbody' }).waitFor();
      const refused = await addFromExample(page, 'different_wheels', 'Bogie vehicle with independently rotating wheels 独立旋转车轮转向架车辆');
      const reason = refused.getByRole('alert');
      await reason.waitFor();
      assert.match(await reason.innerText(), /different_wheels/);
      assert.match(await reason.innerText(), /profile_identifier/);
      await refused.getByRole('button', { name: 'Cancel 取消' }).click();
    }
    for (const { target, position_meters } of car.initial_values.free_bodies)
      await setStation(page, car.name, target, position_meters.x);
    await page.getByRole('searchbox').fill('');
  }
  for (const coupler of recipe.vehicle_definition.point_to_point_hysteretic_springs)
    await addCoupler(page, coupler);
  await (await openMessages(page)).getByRole('button', { name: /positive tolerance/ }).click();
  const tolerance = page.locator('[data-property="series_force_absolute_tolerance_newtons"] input:focus');
  assert.equal(await tolerance.inputValue(), '');
  await tolerance.fill('0.1');
  await tolerance.press('Enter');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();

  await page.getByRole('button', { name: 'Save as 另存为', exact: true }).click();
  const save = page.getByRole('dialog', { name: 'Save as' });
  await save.getByRole('textbox').fill('composed_train');
  await save.getByRole('button', { name: 'Save 保存' }).click();
  await save.waitFor({ state: 'detached' });
  const saved = await readJson(join(directory, 'composed_train.vehicle_project.json'));
  assert.equal(saved.model.subsystems.length, cars.length);
  for (const [index, instance] of saved.model.subsystems.entries()) {
    const car = cars[index]!;
    assert.equal(instance.name, car.name);
    const stations = Object.fromEntries(instance.model.initial_state.free_bodies.map(
      (body: { body_name: string; position_meters: { x: number } }) => [body.body_name, body.position_meters.x]));
    assert.deepEqual(stations, Object.fromEntries(car.initial_values.free_bodies.map((body) => [body.target, body.position_meters.x])));
  }
  assert.deepEqual(saved.model.vehicle_definition.point_to_point_hysteretic_springs,
    recipe.vehicle_definition.point_to_point_hysteretic_springs);
  assert.ok(saved.run.wheel_rail_contact);

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行', disabled: false }).click();
  const readingScene = page.waitForResponse((response) => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'read_scene');
  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  const scene = (await (await readingScene).json()).result;
  for (const car of cars) {
    assert.ok(scene.description.bodies.some((body: { name: string }) => body.name === car.name + '.carbody'));
    await page.getByRole('combobox', { name: 'Object 对象' }).selectOption(car.name + '.front_leading_wheelset');
    await page.getByRole('checkbox', { name: /Lateral displacement.*横移/ }).check();
    await page.getByRole('img', { name: /Lateral displacement/ }).locator('polyline').waitFor({ state: 'attached' });
  }
  const playback = page.getByRole('region', { name: 'Playback 回放' });
  await playback.locator('canvas').waitFor();
  await playback.getByRole('button', { name: 'Play 播放' }).click();
  await playback.getByLabel('Frame time (s) 帧时刻 (s)').filter({ hasText: /^1 s$/ }).waitFor();
});

test('create and attach objects in the middle car and connect descendant frames from the train', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const templates = join(bundledDataRoot, 'apps/vehicle_modeling_web/project_templates');
  const document = await readJson(join(templates, 'empty_rail.vehicle_project.json'));
  document.run = await readJson(join(bundledDataRoot, 'tests/vehicle_project/subsystems/rail_run.json'));
  const trainFile = 'vehicle_library/gz18/consists/three_car.json';
  document.model.subsystems.push({ name: 'train', definition: { data_file: trainFile }, initial_values: {} });
  const file = join(directory, 'nested.vehicle_project.json');
  await writeFile(file, JSON.stringify(document));
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  const openProject = () => page.getByRole('button', { name: 'nested', exact: true }).click();
  await openProject();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();

  const scope = 'train/car_2';
  const row = (key: string) => page.locator(`[data-row="${key}"]`);
  const selected = (address: string) => page.locator('.selection-name').filter({ hasText: address });
  for (const key of ['subsystems', 'instance:train', 'subsystems:train', 'instance:' + scope])
    await row(key).getByRole('button', { name: 'Open', exact: true }).click();
  await row('bodies:' + scope).getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  const create = form.getByRole('button', { name: 'Create 创建' });
  await form.locator('[data-property="name"] input').fill('instrument');
  await create.click();
  await selected(scope + '/instrument').waitFor();
  const body = row('rigid_body:' + scope + '/instrument');
  await body.getByRole('button', { name: 'Open', exact: true }).click();
  await row('markers:rigid_body:' + scope + '/instrument').getByRole('button', { name: 'Create' }).click();
  await form.locator('[data-property="name"] input').fill('instrument_mount');
  await create.click();
  await selected(scope + '/instrument_mount').waitFor();

  await body.locator('.row-label').click();
  await page.getByRole('button', { name: /Change…/ }).click();
  const change = page.locator('.attachment-change');
  await change.getByRole('radio', { name: /Weld joint/ }).click();
  await change.locator('[data-property="name"] input').fill('instrument_weld');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').fill('front_bogie_frame');
  await parent.locator('.choice-name').filter({ hasText: /^front_bogie_frame$/ }).click();
  await change.getByRole('button', { name: /Apply/ }).click();
  await page.locator('.attachment-section').getByRole('button', { name: /train\/car_2\/instrument_weld/ }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator('.attachment-summary').getByText('6 DOF', { exact: true }).waitFor();

  const recipe = await readJson(join(bundledDataRoot, trainFile));
  const extra = { ...recipe.model.vehicle_definition.point_to_point_hysteretic_springs[0],
    name: 'instrument_spring', reference_frame_name: 'car_1/rear_coupler_mount',
    opposite_frame_name: 'car_2/instrument_mount' };
  await addCoupler(page, extra, 'force_elements:train');
  await selected('train/instrument_spring').waitFor();

  const instanceRow = 'subsystems:' + scope;
  const refused = await addFromExample(page, 'different_wheels', 'Bogie vehicle with independently rotating wheels 独立旋转车轮转向架车辆', instanceRow);
  const reason = await refused.getByRole('alert').innerText();
  assert.match(reason, /train\/car_2\/different_wheels/);
  assert.match(reason, /profile\.profile_identifier/);
  await refused.getByRole('button', { name: /Cancel/ }).click();
  await row(instanceRow).getByRole('button', { name: /Add instance/ }).click();
  const add = page.getByRole('dialog', { name: 'Add instance' });
  await add.getByLabel('Name 名称').fill('sensor');
  await add.getByLabel('Source 来源').selectOption('file');
  await add.getByLabel('Definition 定义').fill(join(templates, 'single_body.vehicle_project.json'));
  await add.getByRole('button', { name: 'Add 添加' }).click();
  await selected(scope + '/sensor').waitFor();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor({ state: 'hidden' });

  const [train] = (await readJson(file)).model.subsystems;
  assert.deepEqual(train.model.vehicle_definition.point_to_point_hysteretic_springs.at(-1), extra);
  for (const car of train.model.subsystems) {
    const middle = car.name === 'car_2';
    const mechanics = car.model.vehicle_definition;
    assert.equal(mechanics.rigid_bodies.some((b: { name: string }) => b.name === 'instrument'), middle);
    assert.equal(mechanics.fixed_frames.some((m: { name: string; body_name: string }) =>
      m.name === 'instrument_mount' && m.body_name === 'instrument'), middle);
    assert.deepEqual(car.model.subsystems.map((i: { name: string }) => i.name), middle ? ['sensor'] : []);
  }

  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await openProject();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await pickMiddleBogie(page, scope);
  await row('rigid_body:' + scope + '/carbody').locator('.row-label').click();
  await row('rigid_body:' + scope + '/front_bogie_frame').locator('.row-label').click();
  await selected(scope + '/front_bogie_frame').waitFor();
});
