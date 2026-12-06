import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test, type TestContext } from 'node:test';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingServerCommandChannel } from '../../src/service/modeling_server_command_channel.ts';
import { readProperties } from '../../src/service/vehicle_modeling_service_protocol.ts';
import { formatResultTime, formatResultValue } from '../../src/ui/result_display_format.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';
import { openThreeCarProject, pickMiddleBogie } from './three_car_fixture.ts';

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
  await interval.fill('0.009999999');
  await interval.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();

  const jobs = page.getByRole('region', { name: 'Job 任务' });
  await jobs.getByRole('button', { name: 'Run 运行' }).click();
  const reads: string[] = [];
  page.on('request', (request) => {
    if (!request.url().endsWith('/api/command')) return;
    const { command } = request.postDataJSON();
    if (command !== 'read_sample') reads.push(command);
  });
  const published = await jobs.locator('code').innerText();
  await jobs.getByRole('button', { name: 'View results 查看结果' }).click();
  const playback = page.getByRole('region', { name: 'Playback 回放' });
  const canvas = playback.locator('canvas');
  const sceneOnly = await canvas.boundingBox();
  assert.ok(sceneOnly);
  await page.getByRole('checkbox', { name: /Position Z.*位置 Z/ }).check();
  const plot = page.getByRole('img', { name: /Position Z/ });
  await plot.locator('polyline').waitFor({ state: 'attached' });
  const frame = page.getByLabel('Frame time (s) 帧时刻 (s)');
  const cursor = page.getByRole('slider', { name: 'Cursor (s) 游标 (s)' });
  const jump = page.getByRole('spinbutton', { name: 'Jump to time (s) 跳到时刻 (s)' });
  // One nanosecond before the frame at 0.599999940 s, the jump field already reads 0.6.
  await frameAt(page, 0.599999939);
  assert.equal(await jump.inputValue(), '0.6');
  await jump.focus();
  await jump.press('Tab');
  assert.equal(await cursor.getAttribute('value'), '0.599999939');
  await frame.filter({ hasText: /^0\.59 s$/ }).waitFor();
  await frameAt(page, 0.0005);
  assert.equal(await jump.inputValue(), '0.0005');
  await frameAt(page, 0.926963453);
  assert.equal(await jump.inputValue(), '0.927');
  const [header, ...rows] = (await readFile(join(published, 'observations.tsv'), 'utf8')).trimEnd().split('\n');
  const columns = header!.split('\t');
  const timeColumn = columns.indexOf('time_nanoseconds');
  const recorded = rows.map(row => row.split('\t')).find(fields => Number(fields[timeColumn]) === 926500000)!;
  const sampleTime = formatResultTime(Number(recorded[timeColumn]), 'nanoseconds');
  const sampleLabel = page.getByLabel('Sample time (s) 采样时刻 (s)');
  await sampleLabel.filter({ hasText: sampleTime }).waitFor();
  assert.equal(await sampleLabel.innerText(), sampleTime);
  assert.equal(await page.getByLabel('Cursor value 游标数值').innerText(),
    formatResultValue(Number(recorded[columns.indexOf('body.position_z_meters')])));
  await frameAt(page, 0.6);
  await frame.filter({ hasText: '0.6 s' }).waitFor();
  const disclosure = playback.getByRole('button', { name: 'Playback 回放' });
  const axes = await playback.getByRole('img', { name: 'World axes 世界坐标轴' }).boundingBox();
  const area = await canvas.boundingBox();
  assert.ok(axes && area && axes.width < area.height && axes.y >= area.y);
  assert.ok(sceneOnly.height > area.height);
  const beforeCollapse = await canvas.elementHandle();
  const readsBeforeLayout = reads.length;
  const plotWidth = (await plot.boundingBox())!.width;
  const divider = page.getByRole('separator', { name: /Resize playback and curves/ });
  const bar = await divider.boundingBox();
  assert.ok(bar);
  const x = bar.x + bar.width / 2;
  const yStart = bar.y + bar.height / 2;
  await page.mouse.move(x, yStart);
  await page.mouse.down();
  await page.mouse.move(x, yStart + 60, { steps: 4 });
  await page.mouse.up();
  const draggedHeight = (await canvas.boundingBox())!.height;
  assert.ok(Math.abs(draggedHeight - area.height - 60) < 1);
  assert.ok(await canvas.evaluate((current, previous) => current === previous, beforeCollapse));
  await divider.press('ArrowUp');
  assert.ok((await canvas.boundingBox())!.height < draggedHeight);
  await divider.press('ArrowDown');
  await disclosure.click();
  await canvas.waitFor({ state: 'hidden' });
  assert.equal(await divider.count(), 0);
  await disclosure.click();
  assert.ok(await canvas.evaluate((current, previous) => current === previous, beforeCollapse));
  assert.equal((await canvas.boundingBox())!.height, draggedHeight);
  assert.equal((await plot.boundingBox())!.width, plotWidth);
  assert.equal(reads.length, readsBeforeLayout, 'resizing and folding reuse the loaded scene and curves');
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
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  await search.fill('');
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_geometry"] .row-label').click();
  const replace = page.locator('form[data-command="replace_track_geometry"]');
  await replace.getByRole('combobox').selectOption({ label: 'r300_centerline_superelevation_1100m' });
  const changed = page.waitForResponse((response) => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'replace_track_geometry');
  await replace.getByRole('button', { name: /Apply/ }).click();
  assert.ok((await (await changed).json()).ok);
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor({ state: 'hidden' });
  const edited = await project();
  assert.notDeepEqual(edited.run.track.geometry, original.run.track.geometry);
  assert.notDeepEqual(edited.model.visual_definition, original.model.visual_definition);
  await view.click();
  await firstFrame.waitFor();
  assert.ok(archived.equals(await sceneImage(page)), 'the archived geometry and straight line still render identically');
});

async function openThreeCarAndPickBogie(t: TestContext) {
  const { page, origin, directory } = await modelingBrowser(t);
  await openThreeCarProject({ page, origin, directory });
  const { address, canvas, bogie } = await pickMiddleBogie(page, 'car_2');
  await page.locator('[data-property="mass_kilograms"] input').waitFor();
  assert.ok(await page.getByRole('button', { name: /Remove 删除/ }).isEnabled());

  return { page, origin, canvas, bogie, address };
}

test('the second car retains its own station through undo, redo and save as', async (t) => {
  const { page, origin, address } = await openThreeCarAndPickBogie(t);
  const property = 'initial_state.position_meters';
  const station = page.locator(`[data-property="${property}"] input`).first();
  const send = modelingServerCommandChannel(origin);
  async function position(car: string) {
    const answer = await send('get_properties', { subject: { element: { kind: 'rigid_body', name: `${car}/front_bogie_frame` } } });
    assert.ok(answer.ok);
    return readProperties(answer.result).find((row) => row.name === property)!.value;
  }
  const peers = async () => Promise.all(['car_1', 'car_3'].map(position));
  const originalPeers = await peers();
  const original = await position('car_2');
  assert.ok(Array.isArray(original));
  await station.fill('-15');
  await station.press('Enter');
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor();
  assert.deepEqual(await position('car_2'), [-15, ...original.slice(1)]);
  assert.deepEqual(await peers(), originalPeers);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator(`[data-property="${property}"] input[value="-15.750000000000002"]`).waitFor();
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await page.locator(`[data-property="${property}"] input[value="-15"]`).waitFor();
  await page.getByRole('button', { name: /Save as/ }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByRole('textbox').fill('train_copy');
  await dialog.locator('button[type="submit"]').click();
  await dialog.waitFor({ state: 'detached' });
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: 'train_copy', exact: true }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  await page.getByRole('searchbox').fill('front_bogie_frame');
  await page.locator(`[data-element="rigid_body:${address}"] .row-label`).click();
  await page.locator(`[data-property="${property}"] input[value="-15"]`).waitFor();
  assert.deepEqual(await peers(), originalPeers);
});

test('opening the three-car project checks and runs the train, then plays it on the wheelset timeline', async (t) => {
  const { page, canvas, bogie, address } = await openThreeCarAndPickBogie(t);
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
  const dirty = page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true });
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

test('a child mass refusal selects its body and focuses its editable mass', async (t) => {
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
  const mass = page.locator('[data-property="mass_kilograms"] input:focus');
  await mass.fill('8');
  await mass.press('Enter');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
});
