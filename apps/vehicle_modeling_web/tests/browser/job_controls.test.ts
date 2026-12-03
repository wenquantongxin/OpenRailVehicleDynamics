import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

async function openJobTemplate(t: TestContext, settings: Record<string, unknown>) {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  const template = new URL(`../../../../tools/vehicle_modeling_service/project_templates/${file}`, import.meta.url);
  const project = JSON.parse(await readFile(template, 'utf8'));
  Object.assign(project.simulation, settings);
  await writeFile(join(directory, file), JSON.stringify(project));
  await page.goto(`${origin}/?project=single_body`);
  return { page, controls: page.getByRole('region', { name: 'Job 任务' }) };
}

test('run locates a refused field, then shows the completed time and the published result after reload', async (t) => {
  const { page, controls } = await openJobTemplate(t, { duration_nanoseconds: 0 });
  const run = controls.getByRole('button', { name: 'Run 运行', disabled: false });
  await run.click();
  await page.getByRole('alert').getByRole('button', { name: /terminal time must be positive/ }).click();
  const duration = page.locator('[data-property="duration_seconds"] input:focus');
  await duration.fill('0.02');
  await duration.press('Enter');
  await page.getByText('Check passed', { exact: true }).waitFor();
  await Promise.all([controls.getByText('Running', { exact: true }).waitFor(), run.click()]);
  await controls.getByText('Completed', { exact: true }).waitFor();
  await controls.getByText('0.02 / 0.02 s').waitFor();
  const directory = await controls.locator('code').innerText();
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '41 samples\n');
  await page.reload();
  await controls.getByText(directory, { exact: true }).waitFor();
  await run.waitFor();
});

test('a running job shows accepted time, resumes on reload and can be cancelled', async (t) => {
  // A short time window with enough fixed steps to cancel during the actual computation.
  const duration = 250_000_000;
  const step = 5;
  const { page, controls } = await openJobTemplate(t, { duration_nanoseconds: duration,
    integration: { method: 'zhai', step_size_nanoseconds: step, maximum_internal_steps_per_advance: duration / step } });
  const run = controls.getByRole('button', { name: 'Run 运行', disabled: false });
  await run.click();
  await controls.getByText(/Stage 阶段 · advance/).waitFor();
  const progress = controls.locator('progress:not([value="0"])');
  const time = () => progress.evaluate((element: HTMLProgressElement) => ({ value: element.value, end: element.max }));
  const before = await time();
  assert.ok(before.value > 0 && before.value < before.end);
  assert.equal(before.end, duration / 1e9);
  await controls.getByRole('button', { name: 'Run 运行', disabled: true }).waitFor();
  await page.reload();
  assert.ok((await time()).value >= before.value);
  await controls.getByRole('button', { name: 'Cancel 取消' }).click();
  await controls.getByText('Cancelled', { exact: true }).waitFor();
  await run.waitFor();
  await controls.locator('code').waitFor({ state: 'detached' });
});
