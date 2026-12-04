import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';

async function frameAt(page: Page, seconds: number) {
  const time = page.getByRole('spinbutton', { name: 'Jump to time (s) 跳到时刻 (s)' });
  await time.fill(String(seconds));
  await time.press('Enter');
}

async function sceneImage(page: Page) {
  const canvas = page.locator('.recorded-scene-viewport canvas');
  await canvas.waitFor();
  await page.evaluate(() => new Promise<void>((done) => requestAnimationFrame(() => requestAnimationFrame(() => done()))));
  return canvas.screenshot();
}

test('playback shares the plot cursor, holds recorded poses and reads frames by block', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(`${origin}/?starting_point=single_body`);
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const interval = page.locator('[data-property="frame_period_seconds"] input');
  await interval.fill('0.01');
  await interval.press('Enter');
  await page.getByText('Unsaved changes', { exact: true }).waitFor();

  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行' }).click();
  const reads: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) reads.push(request.postDataJSON().command);
  });
  await jobs.getByRole('button', { name: 'View results 查看结果' }).click();
  await page.getByRole('checkbox', { name: /Position Z.*位置 Z/ }).check();
  const plot = page.getByRole('img', { name: /Position Z/ });
  await plot.locator('polyline').waitFor({ state: 'attached' });
  const frame = page.getByLabel('Frame time (s) 帧时刻 (s)');
  const cursor = page.getByRole('slider', { name: 'Cursor (s) 游标 (s)' });
  await frameAt(page, 0.6);
  await frame.filter({ hasText: '0.6 s' }).waitFor();
  const playback = page.getByRole('region', { name: 'Playback 回放' });
  const disclosure = playback.getByRole('button', { name: 'Playback 回放' });
  const canvas = playback.locator('canvas');
  const axes = await playback.getByRole('img', { name: 'World axes 世界坐标轴' }).boundingBox();
  const area = await canvas.boundingBox();
  assert.ok(axes && area && axes.width < area.height && axes.y >= area.y);
  const beforeCollapse = await canvas.elementHandle();
  await disclosure.click();
  await canvas.waitFor({ state: 'hidden' });
  await disclosure.click();
  assert.ok(await canvas.evaluate((current, previous) => current === previous, beforeCollapse));
  const atFrame = await sceneImage(page);
  const nReads = reads.length;
  await frameAt(page, 0.605);
  assert.equal(await cursor.inputValue(), '0.605');
  assert.ok(atFrame.equals(await sceneImage(page)), 'a time between frames displays the exact recorded pose');
  assert.equal(reads.length, nReads);

  const handle = plot.locator('.plot-cursor-handle');
  await handle.scrollIntoViewIfNeeded();
  const bounds = await plot.locator('.plot-pointer-surface').boundingBox();
  assert.ok(bounds);
  const y = bounds.y + bounds.height / 2;
  await page.mouse.move(bounds.x + 0.605 * bounds.width, y);
  await page.mouse.down();
  await page.mouse.move(bounds.x + 0.85 * bounds.width, y);
  await page.mouse.up();
  assert.ok(Math.abs(Number(await cursor.inputValue()) - 0.85) < 0.005);
  assert.equal(await page.getByRole('spinbutton', { name: 'From 起' }).inputValue(), '0');
  assert.equal(await page.getByRole('spinbutton', { name: 'To 止' }).inputValue(), '1');
  await frame.filter({ hasText: /0\.8[45]/ }).waitFor();
  assert.ok(!atFrame.equals(await sceneImage(page)), 'the following recorded heights change the picture');
  assert.deepEqual(reads.slice(nReads), ['read_scene_frames']);

  const play = playback.getByRole('button', { name: 'Play 播放' });
  const pause = playback.getByRole('button', { name: 'Pause 暂停' });
  await frameAt(page, 0.01);
  await frame.filter({ hasText: '0.01 s' }).waitFor();
  await page.clock.install({ time: new Date('2026-01-01T00:00:00Z') });
  await page.clock.pauseAt(new Date('2026-01-01T00:00:01Z'));
  await play.dispatchEvent('click');
  await page.clock.runFor(96);
  await pause.dispatchEvent('click');
  const paused = Number(await cursor.inputValue());
  assert.ok(paused > 0.07 && paused <= 0.11);
  await page.clock.runFor(96);
  assert.equal(Number(await cursor.inputValue()), paused);
  await playback.getByRole('combobox', { name: 'Speed 倍速' }).selectOption('2');
  await play.dispatchEvent('click');
  await page.clock.runFor(96);
  const faster = Number(await cursor.inputValue()) - paused;
  assert.ok(Math.abs(faster - 2 * (paused - 0.01)) < 0.033);
  await pause.dispatchEvent('click');
  await frameAt(page, 0.985);
  await frame.filter({ hasText: /0\.98/ }).waitFor();
  await play.dispatchEvent('click');
  await page.clock.runFor(64);
  assert.equal(await cursor.inputValue(), '1');
  await play.waitFor();
  await frame.filter({ hasText: '1 s' }).waitFor();
});

test('reopening a run after saving new geometry and a new line shows the archived scene', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(`${origin}/?starting_point=GZ18`);
  await page.getByRole('button', { name: /Save as/ }).click();
  const saveAs = page.getByRole('dialog');
  await saveAs.getByRole('textbox').fill('archived');
  await saveAs.locator('button[type="submit"]').click();
  await saveAs.waitFor({ state: 'detached' });
  const project = () => readFile(join(directory, 'archived.vehicle_project.json'), 'utf8').then(JSON.parse);
  const original = await project();
  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行' }).click();
  const view = jobs.getByRole('button', { name: 'View results 查看结果' });
  await view.click();
  const firstFrame = page.getByLabel('Frame time (s) 帧时刻 (s)').filter({ hasText: '0 s' });
  await firstFrame.waitFor();
  const archived = await sceneImage(page);
  await page.getByRole('button', { name: 'Back to modelling 返回建模' }).click();

  const search = page.getByRole('searchbox');
  await search.fill('carbody_shell');
  await page.locator('[data-element$=":carbody_shell"] .row-label').click();
  const length = page.locator('[data-property="size_meters"] input').first();
  await length.fill('6');
  await length.press('Enter');
  await page.getByText('Unsaved changes', { exact: true }).waitFor();
  await search.fill('');
  await page.locator('[data-row="track"] .row-label').click();
  const replace = page.locator('[data-row="replace_track_geometry"]');
  await replace.getByRole('combobox').selectOption({ label: 'r300_centerline_superelevation_1100m' });
  const changed = page.waitForResponse((response) => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'replace_track_geometry');
  await replace.getByRole('button', { name: /Apply/ }).click();
  assert.ok((await (await changed).json()).ok);
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByText('Unsaved changes', { exact: true }).waitFor({ state: 'hidden' });
  const edited = await project();
  assert.notDeepEqual(edited.run.track.geometry, original.run.track.geometry);
  assert.notDeepEqual(edited.model.visual_definition, original.model.visual_definition);
  await view.click();
  await firstFrame.waitFor();
  assert.ok(archived.equals(await sceneImage(page)), 'the archived geometry and straight line still render identically');
});

test('opening the three-car project checks and runs the train, then plays it on the wheelset timeline', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const project = JSON.parse(await readFile(join(bundledDataRoot, 'vehicle_library/gz18/consists/three_car.json'), 'utf8'));
  for (const car of project.model.subsystems) car.definition = { data_file: 'vehicle_library/gz18/subsystem.json' };
  project.run = JSON.parse(await readFile(join(bundledDataRoot, 'tests/vehicle_project/subsystems/rail_run.json'), 'utf8'));
  project.run.simulation.duration_nanoseconds = 50_000_000;
  project.run.simulation.frame_period_nanoseconds = 10_000_000;
  await writeFile(join(directory, 'three_car.vehicle_project.json'), JSON.stringify(project));

  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  const address = 'car_2/front_bogie_frame';
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  const canvas = page.locator('canvas');
  const box = await canvas.boundingBox();
  assert.ok(box);
  // Zoom onto the second car's front bogie and pick its visible running gear.
  await page.mouse.move(box.x + box.width * 0.392, box.y + box.height * 0.503);
  await page.mouse.wheel(0, -2400);
  const bogie = { x: box.width * 0.406, y: box.height * 0.506 };
  await canvas.hover({ position: bogie });
  await page.locator('.hover-label:visible').filter({ hasText: `Rigid body · ${address}` }).waitFor();
  await canvas.click({ position: bogie });
  const selected = page.locator('.tree-row .row-label[aria-current="true"]');
  await selected.getByText('front_bogie_frame', { exact: true }).waitFor();
  await page.locator('.selection-name').filter({ hasText: address }).waitFor();
  await page.locator('.read-only[data-property="mass_kilograms"]').waitFor();
  assert.equal(await selected.count(), 1);
  assert.equal(await page.getByRole('button', { name: /Remove 删除/ }).count(), 0);

  // The same point picks the individual part once the tree highlights its body.
  await page.locator('[data-element="rigid_body:car_2/carbody"] .row-label').click();
  await page.locator(`[data-element="rigid_body:${address}"] .row-label`).click();
  await canvas.hover({ position: bogie });
  await page.locator('.hover-label:visible').filter({ hasText: 'car_2/front_bogie_frame_' }).waitFor();

  await page.locator('[data-row="wheel_rail"] .row-label').click();
  await page.locator('[data-subject="settings/wheel"] .row-label').click();
  const radius = page.locator('[data-property="nominal_rolling_radius_meters"] input');
  assert.equal(await radius.inputValue(), '0.42');
  await radius.fill('0.42001');
  await radius.press('Enter');
  const dirty = page.getByText('Unsaved changes', { exact: true });
  await dirty.waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await dirty.waitFor({ state: 'hidden' });
  assert.equal(await radius.inputValue(), '0.42');

  await page.locator('[data-subject="settings/contact_computation"] .row-label').click();
  assert.equal(await page.locator('[data-property="profile_origin_mode"] select').inputValue(), 'profile_coordinate');
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/initial_conditions"] .row-label').click();
  await page.locator('[data-property="rail_profile_identifier"]').getByText('uic60_rail_profile').waitFor();
  assert.ok(await page.locator('[data-property="rail_profile_reference_vertical_offset_meters"] input').isEditable());

  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行', disabled: false }).click();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).click();
  await page.getByRole('combobox', { name: 'Object 对象' }).selectOption('car_1.front_leading_wheelset');
  await page.getByRole('checkbox', { name: /Lateral displacement.*横移/ }).check();
  await page.getByRole('img', { name: /Lateral displacement/ }).locator('polyline').waitFor({ state: 'attached' });
  const frame = page.getByLabel('Frame time (s) 帧时刻 (s)');
  await frame.filter({ hasText: '0 s' }).waitFor();
  const first = await sceneImage(page);
  await page.getByRole('button', { name: 'Play 播放' }).click();
  await frame.filter({ hasText: '0.05 s' }).waitFor();
  assert.equal(await page.getByRole('slider', { name: 'Cursor (s) 游标 (s)' }).inputValue(), '0.05');
  assert.ok(!first.equals(await sceneImage(page)), 'the archived three-car train moves during playback');
});

test('a child mass refusal selects its body and focuses its read-only mass', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const template = join(bundledDataRoot, 'tools/vehicle_modeling_service/project_templates/single_body.vehicle_project.json');
  const root = JSON.parse(await readFile(template, 'utf8'));
  const child = structuredClone(root);
  child.run = null;
  child.model.vehicle_definition.rigid_bodies[0].mass_kilograms = 0;
  root.model.subsystems.push({ name: 'payload', definition: { file: 'payload.json' }, initial_values: {} });
  await writeFile(join(directory, 'payload.json'), JSON.stringify(child));
  await writeFile(join(directory, 'invalid_subsystem.vehicle_project.json'), JSON.stringify(root));

  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  await page.getByRole('button', { name: 'invalid_subsystem', exact: true }).click();
  await page.getByRole('button', { name: /Check failed/ }).waitFor();
  const item = (await openMessages(page)).getByRole('listitem').filter({ hasText: 'payload/body' });
  assert.match(await item.innerText(), /finite positive mass/);
  await item.getByRole('button').click();
  await page.locator('.selection-name').filter({ hasText: 'payload/body' }).waitFor();
  const mass = page.locator('.read-only[data-property="mass_kilograms"]:focus');
  await mass.waitFor();
  assert.equal(await mass.evaluate((row) => getComputedStyle(row).outlineStyle), 'solid');
});
