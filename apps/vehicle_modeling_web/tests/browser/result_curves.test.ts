import assert from 'node:assert/strict';
import { readFile, rename } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { formatResultTime, formatResultValue } from '../../src/ui/result_display_format.ts';
import { modelingBrowser, selectResultChannel } from './modeling_browser.ts';

test('a completed cube run opens its height curve and leaves the modelling draft in place', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  await page.locator('[data-element="rigid_body:body"] .row-label').click();
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.fill('2');
  await mass.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();

  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Compute 计算' }).click();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).waitFor();
  const published = await jobs.locator('code').innerText();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).click();
  await selectResultChannel(page, 'observations.tsv', 'body', /Position Z.*位置 Z/);
  const trace = page.getByRole('img', { name: /Position Z/ }).locator('polyline');
  await trace.waitFor();
  const rises = await trace.evaluate((line: SVGPolylineElement) => {
    const points = line.points;
    return points.numberOfItems > 2 && points.getItem(0).y > points.getItem(points.numberOfItems - 1).y;
  });
  assert.ok(rises, 'world Z increases as the freely falling cube descends');

  await page.getByRole('button', { name: 'Back to modelling 返回建模' }).click();
  assert.equal(await mass.inputValue(), '2');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  const moved = join(directory, 'moved result');
  await rename(published, moved);
  await page.getByRole('banner').getByRole('button', { name: 'Computation history 计算记录', exact: true }).click();
  await page.getByText('Open directory', { exact: true }).click();
  await page.getByRole('textbox', { name: 'Result directory 结果目录' }).fill(join(directory, 'no result'));
  await page.getByRole('button', { name: 'Open 打开', exact: true }).click();
  await page.getByText('could not open result metadata').waitFor();
  await page.getByRole('textbox', { name: 'Result directory 结果目录' }).fill(moved);
  const opening = page.waitForResponse((response) => {
    if (!response.url().endsWith('/api/command')) return false;
    const request = response.request().postDataJSON();
    return request.command === 'open_result' && request.result_directory === moved;
  });
  await page.getByRole('button', { name: 'Open 打开', exact: true }).click();
  assert.ok((await (await opening).json()).ok);
  await selectResultChannel(page, 'observations.tsv', 'body', /Position Z.*位置 Z/);
  await trace.waitFor();
});

test('a previous wheelset run shares a time window and cursor across displacement and yaw', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(`${origin}/?starting_point=GZ18`);
  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Compute 计算', disabled: false }).click();
  const published = await jobs.locator('code').innerText();
  await jobs.getByRole('button', { name: 'Dismiss 关闭提示' }).click();
  await jobs.locator('code').waitFor({ state: 'detached' });
  await page.getByRole('banner').getByRole('button', { name: 'Computation history 计算记录', exact: true }).click();
  const row = page.getByRole('rowgroup').filter({ hasText: 'GZ18' });
  await row.getByRole('button', { name: 'Computation details 计算详情' }).click();
  await row.getByText(published, { exact: true }).waitFor();
  await row.getByRole('button', { name: 'View results 查看结果' }).click();
  await selectResultChannel(page, 'observations.tsv', 'front_leading_wheelset', /Lateral displacement.*横移/);
  await selectResultChannel(page, 'observations.tsv', 'front_leading_wheelset', /Yaw angle.*摇头角/);
  const lateral = page.getByRole('img', { name: /Lateral displacement/ });
  const yaw = page.getByRole('img', { name: /Yaw angle/ });
  for (const [plot, unit] of [[lateral, 'm'], [yaw, 'rad']] as const) {
    await plot.locator('polyline').waitFor({ state: 'attached' });
    await plot.getByText(new RegExp(`^(?:${unit}|.*\\(${unit}\\))$`)).waitFor();
  }

  const from = page.getByRole('spinbutton', { name: 'From 起' });
  const to = page.getByRole('spinbutton', { name: 'To 止' });
  await from.fill('0.2');
  await to.fill('0.8');
  await page.getByRole('button', { name: 'Apply 应用' }).click();
  for (const plot of [lateral, yaw]) {
    await plot.getByText('0.2', { exact: true }).first().waitFor();
    await plot.getByText('0.8', { exact: true }).first().waitFor();
  }
  const surface = lateral.locator('.plot-pointer-surface');
  await surface.scrollIntoViewIfNeeded();
  const bounds = await surface.boundingBox();
  assert.ok(bounds);
  const middle = bounds.y + bounds.height / 2;
  await page.mouse.move(bounds.x + bounds.width / 4, middle);
  await page.mouse.down();
  await page.mouse.move(bounds.x + 3 * bounds.width / 4, middle);
  await page.mouse.up();
  await page.waitForFunction(() => {
    const from = document.querySelector<HTMLInputElement>('[aria-label="From 起"]')!;
    const to = document.querySelector<HTMLInputElement>('[aria-label="To 止"]')!;
    return Math.abs(from.valueAsNumber - 0.35) < 0.005 && Math.abs(to.valueAsNumber - 0.65) < 0.005;
  });
  await page.getByRole('button', { name: 'Full range 全程' }).click();
  for (const plot of [lateral, yaw]) await plot.getByText('1', { exact: true }).first().waitFor();
  await surface.click({ position: { x: bounds.width * 0.4, y: bounds.height / 2 } });
  await page.waitForFunction(() => Math.abs(Number(document.querySelector<HTMLInputElement>('[aria-label="Cursor (s) 游标 (s)"]')!.value) - 0.4) < 0.005);
  assert.equal(await lateral.locator('.plot-cursor').getAttribute('x1'), await yaw.locator('.plot-cursor').getAttribute('x1'));

  const slider = page.getByRole('slider', { name: 'Cursor (s) 游标 (s)' });
  const dragArea = await surface.boundingBox();
  assert.ok(dragArea);
  const dragY = dragArea.y + dragArea.height / 2;
  const chartReads: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) chartReads.push(request.postDataJSON().command);
  });
  await page.mouse.move(dragArea.x + Number(await slider.inputValue()) * dragArea.width, dragY);
  await page.mouse.down();
  await page.mouse.move(dragArea.x + 0.71327 * dragArea.width, dragY, { steps: 6 });
  await page.mouse.up();
  const cursor = Number(await slider.inputValue());
  assert.ok(Math.abs(cursor - 0.71327) < 0.005);

  const observations = await readFile(join(published, 'observations.tsv'), 'utf8');
  const [header, ...rows] = observations.trimEnd().split('\n');
  const columns = header!.split('\t');
  const time = columns.indexOf('time_nanoseconds');
  const samples = rows.map((row) => row.split('\t'));
  const next = samples.findIndex((row) => Number(row[time]) > Math.round(cursor * 1e9));
  assert.ok(next > 0);
  const sample = samples[next - 1]!;
  const sampleTick = Number(sample[time]);
  assert.ok(sampleTick < Math.round(cursor * 1e9), 'the dragged cursor falls between recorded samples');
  const sampleTime = formatResultTime(sampleTick, 'nanoseconds');
  const sampleLabel = page.getByLabel('Sample time (s) 采样时刻 (s)');
  await sampleLabel.filter({ hasText: sampleTime }).waitFor();
  assert.equal(await sampleLabel.innerText(), sampleTime);
  for (const [plot, column] of [[lateral, 'lateral_meters'], [yaw, 'yaw_radians']] as const) {
    const value = page.locator('figure').filter({ has: plot }).getByLabel('Cursor value 游标数值');
    assert.equal(await value.innerText(), formatResultValue(Number(sample[columns.indexOf(`front_leading_wheelset.${column}`)])));
  }
  assert.ok(chartReads.includes('read_sample'));
  assert.ok(!chartReads.includes('read_curves'), 'dragging the cursor keeps the plotted curves');
});

test('checked channels across tables keep their order, sample gaps and original tree expansion', async t => {
  const { page, origin } = await modelingBrowser(t);
  const tables = ['first.tsv', 'second.tsv', 'third.tsv'];
  const listed: string[] = [];
  await page.route('**/api/command', async route => {
    const { command, id, table, time_nanoseconds, start_nanoseconds, end_nanoseconds } = route.request().postDataJSON();
    const answer = (result: unknown) => route.fulfill({ json: { id, ok: true, revision: null, result } });
    switch (command) {
      case 'open_result':
        return answer({ directory: '/archive', run: null, tables, start_time_nanoseconds: 0, terminal_time_nanoseconds: 1e9, has_scene: false });
      case 'list_channels':
        listed.push(table);
        return answer({ channels: [
          { object: 'car.body', quantity: 'height', unit: 'm', reference_frame: 'world', column_name: 'z', patch_ordinal: null },
          { object: 'car.body', quantity: 'speed', unit: 'm/s', reference_frame: 'world', column_name: 'v', patch_ordinal: null },
        ] });
      case 'read_curves':
        return answer({ curves: [{ segments: [[[start_nanoseconds, 4], [2e8, 1]], [[8e8, 1], [end_nanoseconds, 4]]] }] });
      case 'read_sample':
        return answer({ time_nanoseconds: time_nanoseconds >= 5e8 ? 5e8 : 0,
          values: [time_nanoseconds >= 5e8 && table === tables[0] ? null : tables.indexOf(table) + 1] });
      default:
        return route.continue();
    }
  });
  await page.goto(origin);
  await page.getByRole('banner').getByRole('button', { name: 'Computation history 计算记录', exact: true }).click();
  await page.getByText('Open directory', { exact: true }).click();
  await page.getByLabel('Result directory 结果目录').fill('archive');
  await page.getByRole('button', { name: 'Open 打开', exact: true }).click();
  const tree = page.getByRole('region', { name: 'Quantities 物理量' });
  const last = tree.getByRole('button', { name: /third.tsv/ });
  await last.waitFor();
  assert.deepEqual(listed, []);
  await last.press('Enter');
  await tree.getByRole('button', { name: 'car.body' }).press('Space');
  await tree.getByRole('checkbox', { name: /height.*world/ }).press('Space');
  await last.click();
  assert.equal(await last.locator('.result-count').innerText(), '1');
  for (const table of tables.slice(0, 2)) await selectResultChannel(page, table, 'car.body', 'height');

  const plots = page.locator('.result-plot');
  await page.getByLabel('From 起').fill('0.1');
  await page.getByLabel('To 止').fill('0.9');
  await page.getByRole('button', { name: 'Apply 应用' }).click();
  for (const plot of await plots.all()) await plot.getByText('0.1', { exact: true }).first().waitFor();
  const jump = page.getByLabel('Jump to time (s) 跳到时刻 (s)');
  await jump.fill('0.6');
  await jump.press('Enter');
  await page.getByLabel('Sample time (s) 采样时刻 (s)').filter({ hasText: '0.5' }).waitFor();
  await plots.locator('output').filter({ hasText: '…' }).first().waitFor({ state: 'hidden' });
  assert.deepEqual(await plots.locator('output').allTextContents(), ['3', '—', '2']);
  assert.equal(await plots.nth(1).locator('polyline').count(), 2);
  const filter = tree.getByRole('button', { name: 'Selected only 只看已选' });
  const speed = tree.getByRole('checkbox', { name: 'speed' });
  assert.equal(await speed.count(), 2);
  await filter.click();
  assert.equal(await speed.count(), 0);
  const values = await tree.locator('output').allInnerTexts();
  assert.deepEqual(values.map(v => v.trim()), ['—', '2', '3']);
  await filter.click();
  assert.equal(await speed.count(), 2);
  assert.equal(await last.getAttribute('aria-expanded'), 'false');
  await plots.first().getByRole('button', { name: /Remove/ }).click();
  await last.click();
  assert.ok(!await tree.locator('.result-table').last().getByRole('checkbox', { name: 'height' }).isChecked());
  await selectResultChannel(page, 'third.tsv', 'car.body', 'height');
  assert.deepEqual(await plots.evaluateAll(nodes => nodes.map(n => n.getAttribute('data-table'))), tables);
  assert.deepEqual(listed, ['third.tsv', 'first.tsv', 'second.tsv']);
  await tree.getByRole('button', { name: 'Clear 清空' }).click();
  assert.equal(await plots.count(), 0);
  assert.equal(await tree.getByRole('checkbox', { checked: true }).count(), 0);
});
