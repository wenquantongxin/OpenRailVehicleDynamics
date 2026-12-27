import assert from 'node:assert/strict';
import { readFile, rename } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { formatResultTime, formatResultValue } from '../../src/ui/result_display_format.ts';
import { modelingBrowser } from './modeling_browser.ts';

test('a completed cube run opens its height curve and leaves the modelling draft in place', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  await page.locator('[data-element="rigid_body:body"] .row-label').click();
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.fill('2');
  await mass.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();

  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行' }).click();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).waitFor();
  const published = await jobs.locator('code').innerText();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).click();
  const height = page.getByRole('checkbox', { name: /Position Z.*位置 Z/ });
  await height.check();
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
  await page.getByRole('banner').getByRole('button', { name: 'Results 结果', exact: true }).click();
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
  await height.check();
  await trace.waitFor();
});

test('a previous wheelset run shares a time window and cursor across displacement and yaw', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(`${origin}/?starting_point=GZ18`);
  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行', disabled: false }).click();
  const published = await jobs.locator('code').innerText();
  await jobs.getByRole('button', { name: 'Clear 清除' }).click();
  await jobs.locator('code').waitFor({ state: 'detached' });
  await page.getByRole('banner').getByRole('button', { name: 'Results 结果', exact: true }).click();
  await page.getByRole('combobox', { name: 'Run 运行记录' }).selectOption(published);
  await page.getByRole('combobox', { name: 'Object 对象' }).selectOption('front_leading_wheelset');
  await page.getByRole('checkbox', { name: /Lateral displacement.*横移/ }).check();
  await page.getByRole('checkbox', { name: /Yaw angle.*摇头角/ }).check();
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
