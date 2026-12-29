import assert from 'node:assert/strict';
import { copyFile, readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';
import type { Locator, Page } from 'playwright-core';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

function numericValues(inputs: Locator) {
  return inputs.evaluateAll(fields => fields.map(field => {
    const value = (field as HTMLInputElement).value;
    return value === '' ? null : Number(value);
  }));
}

test('the settings panel saves the frame interval in nanoseconds and locates a method budget refusal', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  await copyFile(new URL(`../../project_templates/${file}`, import.meta.url), join(directory, file));
  await page.goto(`${origin}/?project=single_body`);
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const cores = page.locator('[data-property="core_count"] input');
  assert.equal(await cores.inputValue(), '1');
  await cores.fill('3');
  await cores.press('Enter');
  const frameInterval = page.locator('[data-property="frame_period_seconds"] input');
  assert.equal(await frameInterval.inputValue(), '0.05');
  await frameInterval.fill('1.000000001');
  await frameInterval.press('Enter');
  const unsaved = page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true });
  await unsaved.waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await unsaved.waitFor({ state: 'hidden' });
  const saved = JSON.parse(await readFile(join(directory, file), 'utf8')).run.simulation;
  assert.equal(saved.frame_period_nanoseconds, 1_000_000_001);
  assert.equal(saved.core_count, 3);
  const method = page.locator('[data-property="method"] select');
  await method.waitFor();
  const rule = page.locator('[data-property="jacobian_increment_rule"] select');
  assert.equal(await rule.inputValue(), 'tolerance_ratio');
  assert.deepEqual(await rule.locator('option').allTextContents(), [
    'Original CVODE formula CVODE 原公式', 'Scale by tolerance ratio 按容差比定尺度',
  ]);
  assert.equal(await page.locator('[data-property="series_force_absolute_tolerance_newtons"]').count(), 0);
  await method.selectOption('newmark');
  assert.equal(await page.locator('[data-property="step_size_seconds"] input').inputValue(), '0.0000125');
  assert.equal(await rule.count(), 0);
  assert.equal(await cores.inputValue(), '3');
  for (const family of ['translation', 'quaternion']) {
    assert.equal(await page.locator(`[data-property^="newton.scales.${family}."] input`).count(), 4);
  }
  assert.equal(await page.locator('[data-property^="newton.scales.angle."]').count(), 0);
  assert.equal(await page.locator('[data-property^="newton.scales.series_force."]').count(), 0);
  assert.equal(await page.locator('[data-property^="newton.scales.tyre_lateral_force."]').count(), 0);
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

test('both kinds of series force element link to shared settings preserved when switching methods', async (t) => {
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
  const method = panel.locator('[data-property="method"] select');
  const tolerances = panel.locator('[data-property*="tolerance"] input');
  const initial = await numericValues(tolerances);
  assert.deepEqual(initial, [1e-6, 1e-6, 1e-5, 1e-6]);
  await method.selectOption('newmark');
  const section = panel.locator('.property-section').filter({ has: page.getByRole('heading', { name: /作用于全部 14 个串联力元的内力状态/ }) });
  await section.getByText('Series force correction (N)', { exact: true }).waitFor();
  assert.deepEqual(await numericValues(section.getByRole('textbox')), [null, null, null]);
  await method.selectOption('cvode_bdf2');
  await section.locator('[data-property="series_force_absolute_tolerance_newtons"] input').waitFor();
  assert.deepEqual(await numericValues(tolerances), initial);
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
});

async function openVttSettings(t: TestContext) {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /VTT/ }).click();
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const duration = page.locator('[data-property="duration_seconds"] input');
  await duration.fill('0.1');
  await duration.press('Enter');
  await page.locator('[data-property="duration_seconds"] input:read-write').waitFor();
  return { page, method: page.locator('[data-property="method"] select') };
}

async function runVtt(page: Page, method: string) {
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  const directory = await job.locator('code').innerText();
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '201 samples\n');
  const settings = JSON.parse(await readFile(join(directory, 'metadata.json'), 'utf8')).numerical_execution_contract;
  const performance = JSON.parse(await readFile(join(directory, 'performance.json'), 'utf8'));
  assert.equal(settings.integrator_recipe_identifier, method);
  assert.ok(!('series_force_absolute_tolerance_newtons' in settings));
  assert.equal(performance.integrator_recipe_identifier, method);

  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  await page.getByRole('combobox', { name: 'Table 数据表' }).selectOption('continuous_states.tsv');
  await page.getByRole('combobox', { name: 'Object 对象' }).selectOption('car1_fl_tyre');
  await page.getByRole('checkbox', { name: 'Lateral force 横向力' }).check();
  await page.getByRole('img', { name: 'Lateral force 横向力' }).locator('polyline').waitFor({ state: 'attached' });
  await page.getByRole('region', { name: 'Playback 回放' }).locator('canvas').waitFor();
  const jump = page.getByRole('spinbutton', { name: /Jump to time/ });
  for (const time of [0, 0.05, 0.1]) {
    await jump.fill(String(time));
    await jump.press('Enter');
    await page.getByLabel('Frame time (s) 帧时刻 (s)').getByText(`${time} s`, { exact: true }).waitFor();
  }
  return settings;
}

test('switching from BDF2 to BDF5 preserves the tyre tolerance through the run', async t => {
  const { page, method } = await openVttSettings(t);
  const tolerance = page.locator('[data-property="tyre_lateral_force_absolute_tolerance_newtons"] input');
  assert.equal(await method.inputValue(), 'cvode_bdf2');
  assert.equal(await tolerance.inputValue(), '0.1');
  await method.selectOption('cvode_bdf5');
  await page.locator('[data-property="method"] select:enabled').waitFor();
  assert.equal(await tolerance.inputValue(), '0.1');
  const rule = page.getByRole('combobox', { name: /Jacobian perturbation rule/ });
  assert.equal(await rule.inputValue(), 'cvode');
  await rule.selectOption('tolerance_ratio');
  await rule.locator('option:checked[value="tolerance_ratio"]').waitFor({ state: 'attached' });
  const settings = await runVtt(page, 'cvode_bdf5');
  assert.equal(settings.tyre_lateral_force_absolute_tolerance_newtons, 0.1);
  assert.equal(settings.jacobian_increment_rule, 'tolerance_ratio');
});

test('a reopened Newmark draft locates the zero tyre residual scale and runs with the edited value', async t => {
  const { page, method } = await openVttSettings(t);
  await method.selectOption('newmark');
  await page.getByText('Tyre lateral force residual (N)', { exact: true }).waitFor();
  await page.getByRole('heading', { name: /作用于全部 12 个轮胎的横向力状态/ }).waitFor();
  const scales = page.locator('[data-property^="newton.scales.tyre_lateral_force."] input');
  assert.deepEqual(await numericValues(scales), [null, null, null]);
  for (const [name, value] of Object.entries({ correction: '1e-8', residual: '0', reference: '30000' })) {
    const input = page.locator(`[data-property="newton.scales.tyre_lateral_force.${name}"] input`);
    await input.fill(value);
    await input.press('Enter');
  }
  const residual = page.locator('[data-property="newton.scales.tyre_lateral_force.residual"] input');
  await page.locator('[data-property="method"] select:enabled').waitFor();
  await page.getByRole('button', { name: 'Save as 另存为', exact: true }).click();
  const save = page.getByRole('dialog', { name: 'Save as' });
  await save.getByRole('textbox').fill('tyre_scales');
  await save.getByRole('button', { name: 'Save 保存' }).click();
  await save.waitFor({ state: 'detached' });

  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'tyre_scales', exact: true }).click();
  await page.getByRole('region', { name: 'New or open' }).waitFor({ state: 'hidden' });
  await (await openMessages(page)).getByRole('button', { name: /positive/ }).click();
  await page.locator('[data-property="newton.scales.tyre_lateral_force.residual"] input:focus').waitFor();
  assert.deepEqual(await numericValues(scales), [1e-8, 0, 3e4]);

  // Only the saved Newmark settings belong to the new session.
  await method.selectOption('radau5');
  await page.locator('[data-property="tyre_lateral_force_absolute_tolerance_newtons"] input').waitFor();
  await (await openMessages(page)).getByRole('button', { name: /positive tolerance/ }).click();
  const tolerance = page.locator('[data-property="tyre_lateral_force_absolute_tolerance_newtons"] input:focus');
  assert.equal(await tolerance.inputValue(), '');
  await method.selectOption('newmark');
  await residual.waitFor();
  assert.deepEqual(await numericValues(scales), [1e-8, 0, 3e4]);
  await residual.fill('2e-8');
  await residual.press('Enter');
  const settings = await runVtt(page, 'newmark');
  assert.equal(settings.step_size_nanoseconds, 12_500);
  assert.ok(!('series_force' in settings.newton.scales));
  assert.deepEqual(settings.newton.scales.tyre_lateral_force, { correction: 1e-8, residual: 2e-8, reference: 3e4 });
});

test('Zhai advances the tyres without ODE tolerances or Newton scales', async t => {
  const { page, method } = await openVttSettings(t);
  await method.selectOption('zhai');
  assert.equal(await page.locator('[data-property="step_size_seconds"] input').inputValue(), '0.0000125');
  assert.equal(await page.locator('[data-property="maximum_internal_steps_per_advance"] input').inputValue(), '1000000');
  assert.equal(await page.locator('[data-property^="newton."], [data-property*="tolerance"]').count(), 0);
  assert.equal((await runVtt(page, 'zhai')).step_size_nanoseconds, 12_500);
});

test('switching from BDF2 through Zhai to Radau5 restores the edited tyre tolerance', async t => {
  const { page, method } = await openVttSettings(t);
  const tolerance = page.locator('[data-property="tyre_lateral_force_absolute_tolerance_newtons"] input');
  await tolerance.fill('0.05');
  await tolerance.press('Enter');
  await method.selectOption('zhai');
  await page.locator('[data-property="step_size_seconds"] input').waitFor();
  await method.selectOption('radau5');
  assert.equal(await tolerance.inputValue(), '0.05');
  assert.equal((await runVtt(page, 'radau5')).tyre_lateral_force_absolute_tolerance_newtons, 0.05);
});
