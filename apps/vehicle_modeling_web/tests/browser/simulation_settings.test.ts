import assert from 'node:assert/strict';
import { copyFile, readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('the settings panel saves the frame interval in nanoseconds and locates a method budget refusal', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  await copyFile(new URL(`../../project_templates/${file}`, import.meta.url), join(directory, file));
  await page.goto(`${origin}/?project=single_body`);
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const frameInterval = page.locator('[data-property="frame_period_seconds"] input');
  assert.equal(await frameInterval.inputValue(), '0.05');
  await frameInterval.fill('1.000000001');
  await frameInterval.press('Enter');
  const unsaved = page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true });
  await unsaved.waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await unsaved.waitFor({ state: 'hidden' });
  assert.equal(JSON.parse(await readFile(join(directory, file), 'utf8')).run.simulation.frame_period_nanoseconds, 1_000_000_001);
  const method = page.locator('[data-property="method"] select');
  await method.waitFor();
  assert.equal(await page.locator('[data-property="series_force_absolute_tolerance_newtons"]').count(), 0);
  await method.selectOption('newmark');
  assert.equal(await page.locator('[data-property="step_size_seconds"] input').inputValue(), '0.0000125');
  assert.equal(await page.locator('[data-property^="newton.scales.force."]').count(), 0);
  assert.equal(await page.locator('[data-property^="newton.scales.tyre."]').count(), 0);
  const duration = page.locator('[data-property="duration_seconds"] input');
  await duration.fill('20');
  await duration.press('Enter');
  const refusal = (await openMessages(page)).getByRole('button', { name: /1600000 internal steps/ });
  await refusal.click();
  assert.equal(await page.locator('.stale-badge').count(), 0);
  const budget = page.locator('[data-property="maximum_internal_steps_per_advance"] input:focus');
  assert.equal(await budget.inputValue(), '1000000');
  await budget.fill('1600000');
  await budget.press('Enter');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  assert.equal(await method.inputValue(), 'newmark');
});

test('both kinds of series force element link to the settings for all their internal states', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /IRW/ }).click();
  const panel = page.locator('.properties-panel');
  for (const name of ['sslatdmp_0_mk_front_BF_SLD', 'front_ss_antihunting_A']) {
    await page.getByRole('searchbox').fill(name);
    await page.locator(`[data-element$=":${name}"] .row-label`).click();
    await panel.getByRole('button', { name: 'Internal force settings 内力数值设置' }).click();
    await panel.getByRole('heading', { name: /作用于全部 14 个串联力元的内力状态/ }).waitFor();
    await panel.locator('[data-property="series_force_absolute_tolerance_newtons"] input').waitFor();
  }
  await panel.locator('[data-property="method"] select').selectOption('newmark');
  const section = panel.locator('.property-section').filter({ has: page.getByRole('heading', { name: /作用于全部 14 个串联力元的内力状态/ }) });
  await section.getByText('Series force correction (N)', { exact: true }).waitFor();
  assert.equal(await section.getByRole('textbox').count(), 3);
});

test('a partial Newmark tyre draft reopens with the missing scale located for editing', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /VTT/ }).click();
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  await page.locator('[data-property="method"] select').selectOption('newmark');
  await page.getByText('Tyre lateral force residual (N)', { exact: true }).waitFor();
  await page.getByRole('heading', { name: /作用于全部 12 个轮胎的横向力状态/ }).waitFor();
  const scales = page.locator('[data-property^="newton.scales.tyre."] input');
  const values = () => scales.evaluateAll(inputs => inputs.map(input => Number((input as HTMLInputElement).value)));
  assert.deepEqual(await values(), [1e-8, 1e-8, 3e4]);
  const residual = page.locator('[data-property="newton.scales.tyre.residual"] input');
  await residual.fill('0');
  await residual.press('Enter');
  await page.getByRole('button', { name: /Check failed/ }).waitFor();
  await page.getByRole('button', { name: 'Save as 另存为', exact: true }).click();
  const save = page.getByRole('dialog', { name: 'Save as' });
  await save.getByRole('textbox').fill('tyre_scales');
  await save.getByRole('button', { name: 'Save 保存' }).click();
  await save.waitFor({ state: 'detached' });

  await page.goto(`${origin}/?project=tyre_scales`);
  await (await openMessages(page)).getByRole('button', { name: /positive/ }).click();
  await page.locator('[data-property="newton.scales.tyre.residual"] input:focus').waitFor();
  assert.deepEqual(await values(), [1e-8, 0, 3e4]);
  await residual.fill('2e-8');
  await residual.press('Enter');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
});
