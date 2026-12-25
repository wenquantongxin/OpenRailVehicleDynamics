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
  await page.getByRole('button', { name: /^Frame pair constraint/ }).click();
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

test('a distance between two sliders can be edited, removed, restored and made anew', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=orthogonal_sliders`);
  const passed = page.getByRole('button', { name: /Check passed 检查通过/ });
  await passed.waitFor();
  const row = page.locator('[data-row="constraints"]');
  await row.locator('.row-label').first().click();
  const link = page.locator('[data-element="distance_constraint:link"]');
  await link.locator('.row-label').click();
  const length = page.locator('[data-property="distance_meters"] input');
  assert.equal(Number(await length.inputValue()), 1);
  await length.fill('1.2');
  await length.press('Enter');
  await page.getByRole('banner').getByRole('button', { name: /Check failed/ }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await passed.waitFor();
  const name = page.locator('[data-property="name"] input');
  await name.fill('bar');
  await name.press('Enter');
  const bar = page.locator('[data-element="distance_constraint:bar"]');
  await bar.waitFor();
  await page.getByRole('button', { name: 'Remove 删除' }).click();
  await page.getByRole('alertdialog').getByRole('button', { name: 'Remove 删除' }).click();
  await bar.waitFor({ state: 'detached' });
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await bar.waitFor();
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await bar.waitFor({ state: 'detached' });
  await row.getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Distance constraint/ }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('link');
  for (const [field, slider] of [['first', 'horizontal'], ['second', 'vertical']] as const) {
    const picker = form.locator(`[data-property="${field}_frame_name"]`);
    await picker.getByRole('combobox').fill(slider);
    await picker.getByRole('option').filter({ hasText: slider + '_slider' }).click();
  }
  await form.locator('[data-property="distance_meters"] input').fill('1');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await link.waitFor();
  await passed.waitFor();
});

test('a longer coupler opens the four bars; closing them again is previewed, applied with the crank held, and undone', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  const mechanisms = page.locator('.open-category').filter({ has: page.getByRole('heading', { name: /机构/ }) });
  await mechanisms.getByRole('button', { name: /弹簧四连杆/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  await page.getByRole('searchbox').fill('coupler_end');
  await page.locator('[data-element="fixed_frame:coupler_end"] .row-label').click();
  const length = page.locator('[data-property="position_in_body_frame_meters"] input').first();
  await length.fill('1.1');
  await length.press('Enter');
  await page.getByRole('searchbox').fill('');
  const failed = page.getByRole('banner').getByRole('button', { name: /Check failed/ });
  await failed.waitFor();

  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/initial_conditions"] .row-label').click();
  const close = page.locator('form[data-command="close_start_on_constraints"]');
  await close.getByText('重新闭合', { exact: true }).waitFor();
  assert.deepEqual(await close.getByRole('group', { name: /保持不动的铰/ }).getByRole('checkbox').evaluateAll(
    (boxes) => boxes.map((box) => (box as HTMLInputElement).value)), ['crank_bearing', 'coupler_bearing', 'rocker_bearing']);
  assert.equal(await close.getByRole('group', { name: /保持不动的自由体/ }).count(), 0);
  await close.getByRole('checkbox', { name: 'crank_bearing' }).check();

  // A preview lists what would move and leaves the project as it is.
  await close.getByRole('button', { name: 'Preview 预览' }).click();
  const status = close.getByRole('status');
  const lines = () => status.locator('p').allInnerTexts();
  await status.getByText(/尚未改动/).waitFor();
  const previewed = await lines();
  assert.equal(previewed.length, 3);
  assert.match(previewed[1]!, /^Joint coupler_bearing 铰 Δq -\S+ rad, Δv \+0 rad\/s$/);
  assert.match(previewed[2]!, /^Joint rocker_bearing 铰 Δq -\S+ rad, Δv \+0 rad\/s$/);
  assert.equal(await failed.count(), 1);
  assert.ok(await close.getByRole('checkbox', { name: 'crank_bearing' }).isChecked(), 'a preview keeps what was ticked');

  await close.getByRole('button', { name: 'Apply 应用' }).click();
  await status.getByText(/已应用/).waitFor();
  assert.deepEqual((await lines()).slice(1), previewed.slice(1));
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await failed.waitFor();
});

test('create a coupling, correct a refused row and reorder both rows together', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin + '/?starting_point=geared_pendulum');
  const passed = page.getByRole('button', { name: /Check passed 检查通过/ });
  await passed.waitFor();
  const group = page.locator('[data-row="constraints"]');
  await group.locator('.row-label').first().click();
  const gears = page.locator('[data-element="coordinate_coupling_constraint:gears"]');
  await gears.locator('.row-label').click();
  await page.getByRole('button', { name: 'Remove 删除' }).click();
  await page.getByRole('alertdialog').getByRole('button', { name: 'Remove 删除' }).click();
  await gears.waitFor({ state: 'detached' });
  await group.getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Coordinate coupling/ }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('drive');
  const field = page.locator('[data-property="terms"]');
  const picks = field.getByRole('combobox');
  const numbers = field.locator('input[inputmode="decimal"]');
  const choose = async (row: number, name: string) => {
    await picks.nth(row).fill(name);
    await field.getByRole('option').filter({ hasText: name }).click();
  };
  await choose(0, 'pivot');
  await numbers.first().fill('3');
  await field.getByRole('button', { name: /Add row/ }).click();
  await choose(1, 'pivot');
  await numbers.nth(1).fill('1');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await field.getByRole('alert').filter({ hasText: /row 2/ }).waitFor();
  assert.equal(await numbers.first().inputValue(), '3');
  await choose(1, 'axle');
  await field.getByRole('button', { name: 'Move up row 2' }).click();
  await field.getByRole('button', { name: /Add row/ }).click();
  await field.getByRole('button', { name: 'Remove row 3' }).click();
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText('drive', { exact: true }).waitFor();
  await passed.waitFor();
  assert.equal(await picks.first().inputValue(), 'axle');
  assert.equal(await numbers.first().inputValue(), '1');
  assert.equal(await picks.nth(1).inputValue(), 'pivot');
  assert.equal(await numbers.nth(1).inputValue(), '3');
});

test('change the gear ratio, close the start and plot both joint torques', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin + '/?starting_point=geared_pendulum');
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  await page.locator('[data-row="constraints"] .row-label').first().click();
  await page.locator('[data-element="coordinate_coupling_constraint:gears"] .row-label').click();
  const rows = page.locator('[data-property="terms"]');
  const numbers = rows.locator('input[inputmode="decimal"]');
  assert.equal(await numbers.first().inputValue(), '3');
  assert.equal(await numbers.nth(1).inputValue(), '1');
  await numbers.first().fill('2');
  const second = rows.getByRole('combobox').nth(1);
  await second.fill('pivot');
  await rows.getByRole('option').filter({ hasText: 'pivot' }).click();
  const apply = rows.getByRole('button', { name: /Apply rows/ });
  await apply.click();
  await rows.getByRole('alert').filter({ hasText: /row 2/ }).waitFor();
  assert.equal(await numbers.first().inputValue(), '2');
  assert.equal(await second.inputValue(), 'pivot');
  await second.fill('axle');
  await rows.getByRole('option').filter({ hasText: 'axle' }).click();
  await apply.click();
  const failed = page.getByRole('banner').getByRole('button', { name: /Check failed/ });
  await failed.waitFor();

  // Undo restores the accepted table even if the next draft was refused.
  await numbers.first().fill('0');
  await numbers.nth(1).fill('0');
  await apply.click();
  await rows.getByRole('alert').filter({ hasText: /nonzero/ }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  assert.equal(await rows.getByRole('alert').count(), 0);
  assert.equal(await numbers.first().inputValue(), '3');
  assert.equal(await numbers.nth(1).inputValue(), '1');
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await failed.waitFor();
  assert.equal(await numbers.first().inputValue(), '2');

  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/initial_conditions"] .row-label').click();
  const close = page.locator('form[data-command="close_start_on_constraints"]');
  await close.getByRole('checkbox', { name: 'pivot' }).check();
  await close.getByRole('button', { name: 'Apply 应用' }).click();
  await close.getByRole('status').getByText(/axle.*Δq \+1\.25 rad/).waitFor();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  // Changing the wheel's joint changes units and leaves the coefficients alone.
  await page.getByRole('searchbox').fill('wheel');
  await page.locator('[data-element="rigid_body:wheel"] .row-label').click();
  await page.getByRole('searchbox').fill('');
  await page.getByRole('button', { name: /Change…/ }).click();
  const change = page.locator('form.attachment-change');
  await change.getByRole('radio', { name: /Prismatic joint/ }).click();
  await change.getByRole('button', { name: 'Apply 应用' }).click();
  const note = page.locator('.properties-panel .form-note').filter({ hasText: /坐标的单位/ });
  await note.waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await note.waitFor({ state: 'hidden' });
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  await job.getByRole('button', { name: 'View results 查看结果' }).click();
  const table = page.getByRole('combobox', { name: 'Table 数据表' });
  await table.selectOption('coupling_torques.tsv');
  await page.getByRole('combobox', { name: 'Object 对象' }).selectOption('gears');
  for (const name of ['pivot', 'axle']) {
    const title = name + ' · Coupling torque 耦合力矩';
    await page.getByRole('checkbox', { name: title }).check();
    await page.locator('figcaption').getByText(title, { exact: true }).waitFor();
    const curve = page.getByRole('img', { name: title }).locator('polyline');
    await curve.waitFor({ state: 'attached' });
  }
});

test('Bricard reaction plots warn for the affected components and show the flags', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=rectangular_bricard`);
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  await job.getByRole('button', { name: 'View results 查看结果' }).click();

  const table = page.getByRole('combobox', { name: 'Table 数据表' });
  const object = page.getByRole('combobox', { name: 'Object 对象' });
  const plot = async (name: RegExp) => {
    await page.getByRole('checkbox', { name }).check();
    const figure = page.locator('figure').filter({ hasText: name });
    await figure.locator('polyline').first().waitFor({ state: 'attached' });
    return figure;
  };
  await table.selectOption('joint_reactions.tsv');
  await object.selectOption('P3');
  const force = await plot(/Joint reaction force X/);
  const warning = await force.getByRole('note').innerText();
  assert.match(warning, /not unique/);
  assert.match(warning, /不唯一/);
  const axial = await plot(/Joint reaction torque Z/);
  assert.equal(await axial.getByRole('note').count(), 0);

  await table.selectOption('joint_reaction_uniqueness.tsv');
  await object.selectOption('P1');
  const flag = await plot(/Unique torque Y/);
  assert.equal(await flag.getByRole('note').count(), 0);
});
