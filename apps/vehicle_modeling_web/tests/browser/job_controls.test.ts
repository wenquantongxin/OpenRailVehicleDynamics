import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

async function openJobTemplate(t: TestContext, settings: Record<string, unknown>) {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.orvd_project.json';
  const template = new URL(`../../project_templates/${file}`, import.meta.url);
  const project = JSON.parse(await readFile(template, 'utf8'));
  Object.assign(project.run.simulation, settings);
  await writeFile(join(directory, file), JSON.stringify(project));
  await page.goto(`${origin}/?project=single_body`);
  return { page, controls: page.getByRole('banner').getByRole('region', { name: 'Job 任务' }) };
}

test('run shows a refusal at the button and in messages, and clearing a finished job survives reload', async (t) => {
  const { page, controls } = await openJobTemplate(t, { duration_nanoseconds: 0 });
  const run = controls.getByRole('button', { name: 'Compute 计算', disabled: false });
  const failed = page.getByRole('banner').getByRole('button', { name: /Check failed/, expanded: false });
  const refusal = /terminal time must be positive/;
  await run.click();
  await controls.getByText(refusal).waitFor();
  await failed.getByLabel('Refusals 拒绝 1', { exact: true }).waitFor();
  const messages = await openMessages(page);
  assert.equal(await messages.getByText(refusal).count(), 1);
  await messages.getByRole('button', { name: refusal }).click();
  const duration = page.locator('[data-property="duration_seconds"] input:focus');
  await duration.fill('0.02');
  await duration.press('Enter');
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  await Promise.all([controls.getByText('Computing in background', { exact: true }).waitFor(), run.click()]);
  await controls.getByText('Completed', { exact: true }).waitFor();
  await page.getByRole('banner').getByRole('button', { name: 'Computation history 计算记录' }).click();
  const row = page.getByRole('rowgroup').filter({ hasText: 'single_body' });
  await row.getByText('0.02 / 0.02 s').waitFor();
  await row.getByRole('button', { name: 'Computation details 计算详情' }).click();
  const directory = await row.locator('.run-path code').innerText();
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '41 samples\n');
  await page.reload();
  const view = controls.getByRole('button', { name: 'View results 查看结果' });
  await view.click();
  assert.equal(await page.locator('.result-location code').textContent(), directory);
  await page.getByRole('button', { name: 'Back to modelling 返回建模' }).click();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await failed.waitFor();
  const clear = controls.getByRole('button', { name: 'Dismiss 关闭提示' });
  await clear.click();
  await clear.waitFor({ state: 'hidden' });
  await page.reload();
  await failed.waitFor();
  assert.equal(await controls.getByText('Completed', { exact: true }).count(), 0);
  assert.equal(await view.count(), 0);
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '41 samples\n');
  await (await openMessages(page)).getByRole('button', { name: refusal }).click();
  assert.equal(await duration.inputValue(), '0');
});

test('a running job shows accepted time, resumes on reload and can be cancelled', async (t) => {
  // A short time window with enough fixed steps to cancel during the actual computation.
  const duration = 250_000_000;
  const step = 5;
  const { page, controls } = await openJobTemplate(t, { duration_nanoseconds: duration,
    integration: { method: 'zhai', step_size_nanoseconds: step, maximum_internal_steps_per_advance: duration / step } });
  const run = controls.getByRole('button', { name: 'Compute 计算', disabled: false });
  await run.click();
  await controls.getByText('Computing in background', { exact: true }).waitFor();
  const progress = controls.locator('progress:not([value="0"])');
  const time = () => progress.evaluate((element: HTMLProgressElement) => ({ value: element.value, end: element.max }));
  const before = await time();
  assert.ok(before.value > 0 && before.value < before.end);
  assert.equal(before.end, duration / 1e9);
  await controls.getByRole('button', { name: 'Compute 计算', disabled: true }).waitFor();
  await page.reload();
  assert.ok((await time()).value >= before.value);
  await controls.getByRole('button', { name: 'Cancel 取消' }).click();
  await controls.getByText('Cancelled', { exact: true }).waitFor();
  await run.waitFor();
  assert.equal(await controls.getByRole('button', { name: 'View results 查看结果' }).count(), 0);
});
