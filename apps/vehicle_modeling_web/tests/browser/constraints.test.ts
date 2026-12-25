import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

test('the four bars show their pin under Constraints, refuse a second pin until it is undone, and plot the pin’s force after the run', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  const mechanisms = page.locator('.open-category').filter({ has: page.getByRole('heading', { name: /机构/ }) });
  await mechanisms.getByRole('button', { name: /弹簧四连杆/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  const row = page.locator('[data-row="constraints"]');
  await row.waitFor();
  assert.equal(await row.getByText('尚未提供', { exact: true }).count(), 0);
  await page.getByRole('searchbox').fill('coupler_pin');
  await page.locator('[data-element="frame_pair_constraint:coupler_pin"] .row-label').click();
  await page.locator('.selection-name').getByText('coupler_pin', { exact: true }).waitFor();
  assert.equal(await page.locator('[data-property="first_frame_name"]').getByRole('combobox').inputValue(), 'coupler_end');
  assert.equal(await page.locator('[data-property="second_frame_name"]').getByRole('combobox').inputValue(), 'rocker_end');
  assert.equal(await page.locator('[data-property="origins_held_along"] select').inputValue(), 'xz');
  assert.equal(await page.locator('[data-property="held_rotation"] select').inputValue(), 'nothing');
  await page.getByRole('searchbox').fill('');

  // A second pin between the same two rods says nothing new: the check names it until it is undone.
  await row.getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('second_pin');
  for (const [field, name] of [['first_frame_name', 'coupler_end'], ['second_frame_name', 'rocker_end']] as const) {
    const picker = form.locator(`[data-property="${field}"]`);
    await picker.getByRole('combobox').fill(name);
    await picker.getByRole('option').filter({ has: page.getByText(name, { exact: true }) }).click();
  }
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText('second_pin', { exact: true }).waitFor();
  await page.getByRole('banner').getByRole('button', { name: /Check failed/ }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  const directory = await job.locator('code').innerText();
  assert.match(await readFile(join(directory, 'COMPLETE'), 'utf8'), /^\d+ samples\n$/);

  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  const title = 'Joint reaction force X 关节反力 X 分量';
  await page.getByRole('combobox', { name: 'Table 数据表' }).selectOption('joint_reactions.tsv');
  await page.getByRole('combobox', { name: 'Object 对象' }).selectOption('coupler_pin');
  await page.getByRole('checkbox', { name: title }).check();
  await page.locator('figcaption').getByText(title, { exact: true }).waitFor();
  await page.getByRole('img', { name: title }).locator('polyline').waitFor({ state: 'attached' });
});
