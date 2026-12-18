import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

test('the initial conditions offer the preload without a value and the running start with a speed', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/initial_conditions"] .row-label').click();
  const offset = page.locator('[data-property="rail_profile_reference_vertical_offset_meters"] input');
  const stated = await offset.inputValue();
  assert.notEqual(Number(stated), 0);

  const preload = page.locator('form[data-command="solve_preload"]');
  const start = page.locator('form[data-command="solve_running_start"]');
  for (const [action, note] of [
    [preload, '其余力元按静止条件参与计算，工程中的初速不变。'],
    [start, '按所填车速求直线运行的位姿、速度、目标轮载和力元的初始内力。'],
  ] as const) {
    await action.locator('.note-mark').hover();
    await page.getByRole('tooltip').filter({ hasText: note }).waitFor();
  }

  assert.equal(await preload.locator('input').count(), 0);
  await preload.getByRole('button', { name: '计算预载荷（位姿不变）' }).click();
  const status = preload.getByRole('status');
  await status.waitFor();
  const lines = await status.locator('p').allInnerTexts();
  assert.equal(lines.length, 3);
  assert.match(lines[1]!, /最大剩余平动加速度 \S+ m\/s², \S+$/);
  assert.match(lines[2]!, /最大剩余转动加速度 \S+ rad\/s², \S+$/);
  assert.equal(await offset.inputValue(), stated);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await status.waitFor({ state: 'detached' });

  const speed = start.getByRole('spinbutton', { name: /车速/ });
  const apply = start.getByRole('button', { name: '求起动状态（弹簧预载荷不变）' });
  await speed.fill('0');
  await apply.click();
  await start.getByRole('alert').filter({ hasText: 'positive speed' }).waitFor();
  await speed.fill('20.1234567');
  await apply.click();
  await start.getByRole('status').filter({ hasText: '20.1234567' }).waitFor();
  assert.equal(Number(await offset.inputValue()), 0);
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByRole('textbox').fill('started');
  await dialog.locator('button[type="submit"]').click();
  await dialog.waitFor({ state: 'hidden' });
  const saved = JSON.parse(await readFile(join(directory, 'started.vehicle_project.json'), 'utf8'));
  const carbody = saved.model.initial_state.free_bodies.find((body: { body_name: string }) => body.body_name === 'carbody');
  assert.equal(carbody.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second.x, 20.1234567);

  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.waitForFunction((value) => document.querySelector<HTMLInputElement>('[data-property="rail_profile_reference_vertical_offset_meters"] input')?.value === value, stated);
});

test('a vehicle on tyres is offered the running start alone, which puts it into its stored state', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /VTT/ }).click();
  await page.getByPlaceholder(/按名称筛选/).fill('car1_fl_spin');
  const wheel = page.locator('[data-subject="element/revolute_joint:car1_fl_spin"] .row-label');
  await wheel.click();
  const rate = page.locator('[data-property="initial_state.angular_rate_radians_per_second"] input');
  const stored = Number(await rate.inputValue());
  await rate.fill('0');
  await rate.press('Enter');
  await page.waitForFunction(() => !document.querySelector<HTMLInputElement>('[data-property="initial_state.angular_rate_radians_per_second"] input')?.disabled);
  await page.getByPlaceholder(/按名称筛选/).fill('');

  const globals = page.locator('[data-subject="settings/initial_conditions"] .row-label');
  if (!await globals.isVisible()) await page.locator('[data-row="globals"] .row-label').click();
  await globals.click();
  const start = page.locator('form[data-command="solve_running_start"]');
  await start.locator('.note-mark').hover();
  await page.getByRole('tooltip').filter({ hasText: /按所填车速求自由行驶时的位姿、速度、力元的初始内力和轮胎横向力。$/ }).waitFor();
  assert.equal(await page.locator('form[data-command="solve_preload"]').count(), 0);
  await start.getByRole('spinbutton', { name: /车速/ }).fill('6');
  await start.getByRole('button', { name: '求起动状态（弹簧预载荷不变）' }).click();
  await start.getByRole('status').waitFor();

  await page.getByPlaceholder(/按名称筛选/).fill('car1_fl_spin');
  await wheel.click();
  await page.waitForFunction(() => Number(document.querySelector<HTMLInputElement>('[data-property="initial_state.angular_rate_radians_per_second"] input')?.value) !== 0);
  assert.ok(Math.abs(Number(await rate.inputValue()) - stored) < 1e-9);
});

test('an element keeps the preload component it is set to keep, which the calculation names below its button', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /GZ18/ }).click();
  await page.getByPlaceholder(/按名称筛选/).fill('front_left_air_spring');
  const spring = page.locator('[data-subject="element/translational_spring_damper:front_left_air_spring"] .row-label');
  await spring.click();
  const vertical = page.locator('[data-property="initial_state.force_on_reference_end_in_reference_frame_newtons"] input').nth(2);
  await vertical.fill('60000');
  await vertical.press('Enter');
  const kept = page.locator('[data-property="initial_state.components_kept_by_preload"] select');
  await kept.selectOption('z');
  await page.waitForFunction(() => !document.querySelector<HTMLSelectElement>('[data-property="initial_state.components_kept_by_preload"] select')?.disabled);
  await page.getByPlaceholder(/按名称筛选/).fill('');

  const globals = page.locator('[data-subject="settings/initial_conditions"] .row-label');
  if (!await globals.isVisible()) await page.locator('[data-row="globals"] .row-label').click();
  await globals.click();
  const preload = page.locator('form[data-command="solve_preload"]');
  const apply = preload.getByRole('button', { name: /计算预载荷/ });
  const named = preload.getByRole('listitem').filter({ hasText: 'front_left_air_spring (Z)' });
  await named.waitFor();
  assert.ok((await named.boundingBox())!.y > (await apply.boundingBox())!.y, 'the list stands above the button, which a long one would push away');
  await apply.click();
  await preload.getByRole('status').waitFor();

  await page.getByPlaceholder(/按名称筛选/).fill('air_spring');
  await spring.click();
  assert.equal(await vertical.inputValue(), '60000');
  assert.equal(await kept.inputValue(), 'z');
  await page.locator('[data-subject="element/translational_spring_damper:front_right_air_spring"] .row-label').click();
  await page.waitForFunction(() => document.querySelector<HTMLInputElement>('[data-property="name"] input')?.value === 'front_right_air_spring');
  assert.ok(Math.abs(Number(await vertical.inputValue()) - 89852.655) < 1e-3);
});
