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

  const action = page.getByRole('combobox', { name: /Action 操作/ });
  await action.selectOption('solve_preload');
  const preload = page.locator('form[data-command="solve_preload"]');
  await preload.getByText('覆盖已有数值').waitFor();
  assert.equal(await preload.locator('input').count(), 0);
  await preload.getByRole('button', { name: /Apply/ }).click();
  await preload.getByRole('status').filter({ hasText: '计算预载荷' }).waitFor();
  assert.equal(await offset.inputValue(), stated);

  await action.selectOption('solve_straight_running_start');
  const start = page.locator('form[data-command="solve_straight_running_start"]');
  const speed = start.getByLabel(/车速/);
  const apply = start.getByRole('button', { name: /Apply/ });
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
