import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { BoxGeometry, CylinderGeometry, Mesh } from 'three';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, observeRenderedScene, type RenderedCanvas } from './modeling_browser.ts';

test('the road vehicle starting point displays the three VTT bodies and twelve wheels, passes its check and plots tyre and joint forces after the run', async t => {
  const { page, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  await page.goto(origin);
  const road = page.locator('.open-category').filter({ has: page.getByRole('heading', { name: /道路车辆/ }) });
  await road.getByRole('button', { name: /VTT/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  await page.waitForFunction(() => {
    let bodies = 0, wheels = 0;
    document.querySelector<RenderedCanvas>('.viewport canvas')?.view?.scene.traverseVisible(object => {
      const geometry = (object as Mesh).geometry;
      if (geometry?.type === 'BoxGeometry' || geometry?.type === 'RoundedBoxGeometry') {
        if ((geometry as BoxGeometry).parameters.width === 8.8) ++bodies;
      } else if (geometry?.type === 'CylinderGeometry') {
        const { radiusTop, height } = (geometry as CylinderGeometry).parameters;
        if (radiusTop === 0.5 && height === 0.25) ++wheels;
      }
    });
    return bodies === 3 && wheels === 12;
  });

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  const directory = await job.locator('code').innerText();
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '2001 samples\n');

  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  for (const [table, object, title] of [
    ['tyre_observations.tsv', 'car1_fl_tyre', 'Normal force 法向力'],
    ['continuous_states.tsv', 'car1_fl_tyre', 'Lateral force 横向力'],
    ['joint_reactions.tsv', 'joint12', 'Joint reaction force X 关节反力 X 分量'],
  ] as const) {
    await page.getByRole('combobox', { name: 'Table 数据表' }).selectOption(table);
    await page.getByRole('combobox', { name: 'Object 对象' }).selectOption(object);
    await page.getByRole('checkbox', { name: title }).check();
    await page.locator('figcaption').getByText(title, { exact: true }).waitFor();
    await page.getByRole('img', { name: title }).locator('polyline').waitFor({ state: 'attached' });
  }
});

test('a prismatic attachment and a torque couple survive saving and reopening a single-body project', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /Single rigid body/ }).click();
  const form = page.locator('form.creation-form');
  async function addBody(name: string) {
    await page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' }).click();
    await form.locator('[data-property="name"] input').fill(name);
    await form.getByRole('button', { name: 'Create 创建' }).click();
    await page.locator('.selection-name').getByText(name, { exact: true }).waitFor();
  }
  await addBody('slider');
  await page.getByRole('button', { name: /Change…/ }).click();
  const change = page.locator('form.attachment-change');
  await change.getByRole('radio', { name: /Prismatic joint/ }).click();
  await change.locator('[data-property="name"] input').fill('slide');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').fill('body');
  await parent.locator('.choice-name').filter({ hasText: /^body$/ }).click();
  await change.getByRole('button', { name: 'Apply 应用' }).click();
  await page.locator('.attachment-links').getByRole('button', { name: /slide/ }).waitFor();

  await addBody('guide');
  await page.locator('[data-row="force_elements"]').getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Active torque couple/ }).click();
  await form.locator('[data-property="channel_name"] input').fill('drive');
  const bodies = { axis_provider_body_name: 'guide', driven_body_name: 'slider', reaction_body_name: 'body' };
  for (const [field, name] of Object.entries(bodies)) {
    const picker = form.locator(`[data-property="${field}"]`);
    await picker.getByRole('combobox').fill(name);
    await picker.getByRole('option', { name, exact: true }).click();
  }
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText('drive', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  await page.getByRole('button', { name: /Save as/ }).click();
  const save = page.getByRole('dialog', { name: 'Save as' });
  await save.getByRole('textbox').fill('road_build');
  await save.getByRole('button', { name: 'Save 保存' }).click();
  await save.waitFor({ state: 'detached' });
  await page.goto(`${origin}/?project=road_build`);
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  await page.getByRole('searchbox').fill('slide');
  await page.locator('[data-element="prismatic_joint:slide"] .row-label').click();
  assert.equal(await page.locator('[data-property="parent_frame_name"]').getByRole('combobox').inputValue(), 'body');
  assert.equal(await page.locator('[data-property="child_frame_name"]').getByRole('combobox').inputValue(), 'slider');
  await page.getByRole('searchbox').fill('drive');
  await page.locator('[data-element="active_torque_couple:drive"] .row-label').click();
  for (const [field, name] of Object.entries(bodies))
    assert.equal(await page.locator(`[data-property="${field}"]`).getByRole('combobox').inputValue(), name);
});

test('an empty road project saves and reopens a wheel, an angle-driven frame and a tyre loaded from the library', async t => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(origin);
  const road = page.locator('.open-category').filter({ has: page.getByRole('heading', { name: /道路车辆/ }) });
  await road.getByRole('button', { name: /空路面工程/ }).click();
  const form = page.locator('form.creation-form');
  async function begin(row: string, name: string) {
    await page.locator(`[data-row="${row}"]`).getByRole('button', { name: 'Create' }).click();
    await form.locator('[data-property="name"] input').fill(name);
  }
  async function choose(field: string, name: string) {
    const picker = form.locator(`[data-property="${field}"]`);
    await picker.getByRole('combobox').fill(name);
    await picker.getByRole('option').filter({ has: page.getByText(name, { exact: true }) }).click();
  }
  async function create(name: string) {
    await form.getByRole('button', { name: 'Create 创建' }).click();
    await page.locator('.selection-name').getByText(name, { exact: true }).waitFor();
  }
  await begin('bodies', 'chassis');
  await create('chassis');
  await begin('bodies', 'wheel');
  await form.getByRole('radio', { name: /Revolute joint/ }).click();
  await form.locator('.joint-fields [data-property="name"] input').fill('spin');
  await choose('parent_frame_name', 'chassis');
  await create('wheel');
  await begin('angle_driven_frames', 'steering_frame');
  await choose('parent_frame_name', 'chassis');
  await form.locator('[data-property="angle_channel_name"] input').fill('front_axle');
  await create('steering_frame');
  await begin('tyre_road', 'front_tyre');
  await choose('wheel_body_name', 'wheel');
  await form.locator('[data-property="lateral_friction"] input').fill('0.75');
  await create('front_tyre');
  const asset = 'vtt/tyre_properties/vtt_reference_tyre.json';
  const load = page.locator('form[data-command="replace_tyre_parameters"]');
  await load.getByRole('combobox').selectOption({ label: asset });
  await load.getByRole('button', { name: 'Apply 应用' }).click();
  await load.locator('.action-receipt').waitFor();

  await page.getByRole('button', { name: /Save as/ }).click();
  const save = page.getByRole('dialog', { name: 'Save as' });
  await save.getByRole('textbox').fill('road_parts');
  await save.getByRole('button', { name: 'Save 保存' }).click();
  await save.waitFor({ state: 'detached' });
  const { model } = JSON.parse(await readFile(join(directory, 'road_parts.vehicle_project.json'), 'utf8'));
  const [tyre] = model.vehicle_definition.tyre_road_contacts;
  const parameters = JSON.parse(await readFile(join(bundledDataRoot, 'vehicle_library', asset), 'utf8'));
  assert.deepEqual(tyre.parameters, parameters);
  assert.equal(tyre.lateral_friction, 0.75);
  assert.deepEqual(model.initial_state.tyre_lateral_forces, [{ tyre_name: 'front_tyre', lateral_force_newtons: 0 }]);

  await page.goto(`${origin}/?project=road_parts`);
  async function select(kind: string, name: string) {
    await page.getByRole('searchbox').fill(name);
    await page.locator(`[data-element="${kind}:${name}"] .row-label`).click();
    await page.locator('.selection-name').getByText(name, { exact: true }).waitFor();
  }
  await select('revolute_joint', 'spin');
  assert.equal(await page.locator('[data-property="parent_frame_name"] input').inputValue(), 'chassis');
  assert.equal(await page.locator('[data-property="child_frame_name"] input').inputValue(), 'wheel');
  await select('angle_driven_frame', 'steering_frame');
  assert.equal(await page.locator('[data-property="angle_channel_name"] input').inputValue(), 'front_axle');
  await select('tyre_road_contact', 'front_tyre');
  assert.equal(await page.locator('[data-property="wheel_body_name"] input').inputValue(), 'wheel');
  for (const [key, value] of Object.entries(parameters))
    assert.equal(Number(await page.locator(`[data-property="parameters.${key}"] input`).inputValue()), value, key);
});
