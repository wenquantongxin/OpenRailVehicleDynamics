import assert from 'node:assert/strict';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';
import { openThreeCarProject, readJson } from './three_car_fixture.ts';

test('picking or creating opens properties and only the panel button collapses them', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  await page.getByRole('button', { name: /Overview 全景/ }).waitFor();

  const panel = page.locator('.properties-panel');
  const expand = panel.getByRole('button', { name: 'Expand properties 展开属性' });
  const collapse = panel.getByRole('button', { name: 'Collapse properties 收起属性' });
  await expand.waitFor();
  const canvas = page.locator('.viewport canvas');
  const full = await canvas.boundingBox();
  assert.ok(full);
  const rail = (await expand.boundingBox())!;
  assert.ok(rail.width > 0 && rail.width < 40);
  assert.equal(full.x + full.width, (await panel.boundingBox())!.x);

  await canvas.click();
  await panel.locator('[data-property="mass_kilograms"] input').waitFor();
  assert.ok((await canvas.boundingBox())!.width < full.width);

  await canvas.click({ position: { x: 15, y: 80 } });
  await panel.locator('.panel-empty').waitFor();
  assert.ok(await collapse.isVisible());
  await collapse.click();
  await expand.waitFor();
  assert.equal((await canvas.boundingBox())!.width, full.width);

  const add = page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' });
  await add.click();
  const form = panel.locator('form.creation-form');
  const name = form.locator('[data-property="name"] input');
  await name.fill('first_draft');
  await add.click();
  await page.waitForFunction(() => document.querySelector<HTMLInputElement>('.creation-form [data-property="name"] input')?.value === '');
  await form.getByRole('button', { name: 'Cancel 取消' }).click();
  await panel.locator('.panel-empty').waitFor();
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: /Empty rail project/ }).click();
  await page.locator('header .edited-name').filter({ hasText: 'empty_rail' }).waitFor();
  await expand.waitFor();
});

test('a spring stays in its car while picking, browsing and closing the properties panel', async (t) => {
  const browser = await modelingBrowser(t);
  const file = await openThreeCarProject(browser);
  const { page } = browser;
  await page.setViewportSize({ width: 1000, height: 810 });
  const row = (key: string) => page.locator(`[data-row="${key}"]`);
  for (const key of ['subsystems', 'instance:car_2'])
    await row(key).getByRole('button', { name: 'Open', exact: true }).click();
  await row('force_elements:car_2').getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Point-to-point linear spring/ }).click();
  const form = page.locator('form.creation-form');
  const name = form.locator('[data-property="name"] input');
  const spring = 'secondary_spring';
  const ends = { reference_frame_name: 'front_coupler_mount', opposite_frame_name: 'front_bogie_frame' };
  await name.fill(spring);
  for (const [property, frame] of Object.entries(ends)) {
    const field = form.locator(`[data-property="${property}"]`);
    await field.getByRole('combobox').fill(frame);
    await field.locator('.choice-name').filter({ hasText: new RegExp('^' + frame + '$') }).click();
  }

  const canvas = page.locator('.viewport canvas');
  await canvas.click({ position: { x: 20, y: 120 } });
  assert.equal(await name.inputValue(), spring);
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  const side = (await canvas.boundingBox())!;
  const firstCar = { x: side.width * 0.3, y: side.height / 2 - 8 };
  await canvas.hover({ position: firstCar });
  await page.locator('.hover-label:visible').filter({ hasText: 'Rigid body · car_1/carbody' }).waitFor();
  await canvas.click({ position: firstCar });
  await row('rigid_body:car_1/carbody').locator('[aria-current="true"]').waitFor();
  await row('instance:car_2').locator('.row-label').click();
  await row('instance:car_2').locator('[aria-current="true"]').waitFor();
  const globals = row('globals').locator('.row-toggle');
  await globals.click();
  assert.equal(await globals.getAttribute('aria-expanded'), 'true');
  await globals.click();
  await page.mouse.move(side.x + 35, side.y + 120);
  await page.mouse.down();
  await page.mouse.move(side.x + 90, side.y + 150, { steps: 5 });
  await page.mouse.up();
  assert.ok(await row('instance:car_2').locator('[aria-current="true"]').isVisible());
  await page.getByRole('button', { name: 'Collapse properties 收起属性' }).click();
  await form.waitFor({ state: 'hidden' });
  assert.equal(await form.count(), 1);
  await page.keyboard.press('Tab');
  assert.equal(await form.locator(':focus').count(), 0);
  await page.getByRole('button', { name: 'Expand properties 展开属性' }).click();
  assert.equal(await name.inputValue(), spring);
  for (const [property, frame] of Object.entries(ends))
    assert.equal(await form.locator(`[data-property="${property}"] input`).inputValue(), frame);

  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').filter({ hasText: 'car_2/' + spring }).waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByText('Unsaved changes', { exact: true }).waitFor({ state: 'hidden' });
  const stored = [];
  for (const car of (await readJson(file)).model.subsystems) {
    for (const force of car.model.vehicle_definition.point_to_point_linear_spring_dampers) {
      if (force.name === spring) stored.push([car.name, force.reference_frame_name, force.opposite_frame_name]);
    }
  }
  assert.deepEqual(stored, [['car_2', ends.reference_frame_name, ends.opposite_frame_name]]);
});

test('attachment from the joints row or body properties keeps its body when selection changes', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  const row = (key: string) => page.locator(`[data-row="${key}"]`);
  await row('bodies').getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('body');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await form.getByRole('alert').waitFor();
  assert.equal(await form.locator('[data-property="name"] input').inputValue(), 'body');
  await form.locator('[data-property="name"] input').fill('sensor');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  const sensor = row('rigid_body:sensor');
  await sensor.locator('[aria-current="true"]').waitFor();
  const body = row('rigid_body:body');
  const change = page.locator('form.attachment-change');

  await page.getByRole('button', { name: 'Collapse properties 收起属性' }).click();
  await row('joints').getByRole('button', { name: 'Create' }).click();
  await page.locator('.properties-panel').getByRole('button', { name: 'sensor', exact: true }).click();
  await body.locator('.row-label').click();
  await body.locator('[aria-current="true"]').waitFor();
  assert.equal(await page.locator('.selection-name').innerText(), 'sensor');
  await change.getByRole('button', { name: 'Cancel 取消' }).click();
  await page.locator('.selection-name').filter({ hasText: /^body$/ }).waitFor();

  await sensor.locator('.row-label').click();
  await page.getByRole('button', { name: /Change…/ }).click();
  await change.getByRole('radio', { name: /Weld joint/ }).click();
  const name = change.locator('[data-property="name"] input');
  await name.fill('invalid/name');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').fill('body');
  await parent.locator('.choice-name').filter({ hasText: /^body$/ }).click();
  await page.locator('.viewport canvas').click({ position: { x: 15, y: 80 } });
  await body.locator('.row-label').click();
  await body.locator('[aria-current="true"]').waitFor();
  assert.equal(await page.locator('.selection-name').innerText(), 'sensor');
  const apply = change.getByRole('button', { name: 'Apply 应用' });
  await apply.click();
  await change.getByRole('alert').waitFor();
  assert.equal(await name.inputValue(), 'invalid/name');
  assert.equal(await parent.getByRole('combobox').inputValue(), 'body');
  await name.fill('sensor_weld');
  await apply.click();
  await page.locator('.selection-name').filter({ hasText: /^body$/ }).waitFor();
  await sensor.locator('.row-label').click();
  await page.locator('.attachment-section').getByRole('button', { name: /sensor_weld/ }).waitFor();
});

test('unavailable tree rows disclose their notes without changing the selection', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.waitFor();
  const tree = page.getByRole('navigation', { name: 'Model tree' });
  await tree.locator('[data-row="globals"] .row-toggle').click();

  for (const [key, description] of [
    ['constraints', '闭合运动链的约束。'],
    ['views', '三维视图的保存视角。'],
  ] as const) {
    const row = tree.locator(`[data-row="${key}"]`);
    const toggle = row.locator('.row-toggle');
    const note = tree.getByText(description, { exact: true });
    assert.ok(await row.getByText('尚未提供', { exact: true }).isVisible());
    assert.equal(await toggle.getAttribute('aria-expanded'), 'false');
    assert.equal(await note.isVisible(), false);
    await toggle.click();
    await note.waitFor();
    assert.equal(await toggle.getAttribute('aria-expanded'), 'true');
    assert.ok(await mass.isVisible());
    await toggle.press('Space');
    await note.waitFor({ state: 'hidden' });
    assert.equal(await toggle.getAttribute('aria-expanded'), 'false');
    assert.ok(await mass.isVisible());

    const title = row.locator('.row-title');
    await title.click();
    await note.waitFor();
    assert.ok(await mass.isVisible());
    await title.click();
    await note.waitFor({ state: 'hidden' });
    assert.ok(await mass.isVisible());
  }
});
