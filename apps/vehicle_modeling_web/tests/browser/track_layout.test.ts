import assert from 'node:assert/strict';
import { cp, mkdtemp, readdir, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { basename, join, resolve } from 'node:path';
import { test } from 'node:test';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('a starting section with another rail reports the datum and accepts the value for that rail', async (t) => {
  const files = await mkdtemp(join(tmpdir(), 'orvd-datum-'));
  t.after(() => rm(files, { recursive: true, force: true }));
  const trackLibrary = 'track_library';
  const wheels = 'vehicle_library/gz18/wheel_profiles';
  await cp(join(bundledDataRoot, trackLibrary), join(files, trackLibrary), { recursive: true });
  await cp(join(bundledDataRoot, wheels), join(files, wheels), { recursive: true });
  const sections = join(files, trackLibrary, 'cross_sections');
  const section = JSON.parse(await readFile(join(sections, 'standard_gauge.json'), 'utf8'));
  const profile = JSON.parse(await readFile(resolve(sections, section.rail_profile_path), 'utf8'));
  await writeFile(join(files, trackLibrary, 'rail_profiles', 'other.json'), JSON.stringify({ ...profile, profile_identifier: 'other_rail' }));
  await writeFile(join(sections, 'other.json'), JSON.stringify({ ...section, rail_profile_path: '../rail_profiles/other.json' }));

  const { page, origin } = await modelingBrowser(t, files);
  await page.goto(origin);
  const gz18 = page.locator('.template-choice').filter({ has: page.getByRole('button', { name: /GZ18/ }) });
  await gz18.getByRole('combobox', { name: /cross section/i }).selectOption({ label: 'other' });
  await gz18.getByRole('button').click();
  const refusal = (await openMessages(page)).getByRole('button', { name: /rail vertical datum/ });
  await refusal.click();
  const datumProfile = page.locator('[data-property="rail_profile_identifier"]');
  await datumProfile.getByText(profile.profile_identifier, { exact: true }).waitFor();
  const offset = page.locator('[data-property="rail_profile_reference_vertical_offset_meters"] input');
  const value = await offset.inputValue();
  await offset.fill('');
  await offset.fill(value);
  await offset.press('Enter');
  await page.getByText('Check passed', { exact: true }).waitFor();
  await datumProfile.getByText('other_rail', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await openMessages(page);
  await refusal.waitFor();
});

test('choosing a curve places the vehicle on it and a confirmed replacement takes one undo', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  const template = page.locator('.template-choice').filter({ has: page.getByRole('button', { name: /GZ18/ }) });
  const library = template.getByRole('combobox', { name: /Line geometry/ });
  await library.waitFor();
  const files = await readdir(join(bundledDataRoot, 'track_library/geometries'), { withFileTypes: true });
  assert.equal(await library.locator('option').count(), files.filter((file) => file.isFile() && file.name.endsWith('.json')).length);
  assert.equal(basename(await library.inputValue()), 'straight_level_2000m.json');
  await library.selectOption({ label: 'r300_centerline_superelevation_1100m' });
  const nextPreview = () => page.waitForResponse((response) =>
    response.url().endsWith('/api/command') && response.request().postDataJSON()?.command === 'get_preview')
    .then(async (response) => (await response.json()).result.preview);
  const first = nextPreview();
  await template.getByRole('button').click();
  const initial = await first;
  assert.ok(initial.path_frames.some((p: { origin: number[] }) => Math.abs(p.origin[1]!) > 1));
  const canvas = page.locator('canvas');
  const pointAtVehicle = async (revision: number) => {
    await page.locator('header .meta').getByText(String(revision), { exact: true }).waitFor();
    const box = await canvas.boundingBox();
    assert.ok(box);
    // In the side view the carbody shell lies above the gap over the running gear.
    await page.mouse.move(box.x + box.width / 2, box.y + box.height * 0.43);
    await page.locator('.hover-label:visible').filter({ hasText: 'Rigid body · carbody' }).waitFor();
  };
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  await pointAtVehicle(initial.project_revision);
  const globals = page.locator('[data-row="globals"]');
  await globals.locator('.row-label').click();
  await page.locator('[data-subject="settings/vehicle_layout_zero"] .row-label').click();
  const station = page.locator('[data-property="vehicle_layout_reference_track_station_meters"] input');
  const stationMeters = 300;
  await station.fill(String(stationMeters));
  const tilted = nextPreview();
  await station.press('Enter');
  const carbody = (preview: { rigid_bodies: { element: { name: string }; origin_in_drawing_frame_meters: number[]; rotation_drawing_from_body: number[][] }[] }) =>
    preview.rigid_bodies.find((body) => body.element.name === 'carbody')!;
  const onCurve = await tilted;
  const curved = carbody(onCurve);
  assert.ok(Math.abs(curved.origin_in_drawing_frame_meters[1]!) > 1);
  assert.ok(Math.abs(curved.rotation_drawing_from_body[2]![1]!) > 0.05);
  await pointAtVehicle(onCurve.project_revision);
  await page.locator('[data-row="track"] .row-label').click();
  const sent: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) sent.push(request.postDataJSON().command);
  });
  const replacement = page.getByRole('combobox', { name: /Replace line geometry/ });
  const apply = page.getByRole('button', { name: /Apply 应用/ });
  assert.equal(await replacement.inputValue(), '');
  assert.equal(await apply.isDisabled(), true);
  await replacement.focus();
  await replacement.press('ArrowUp');
  await replacement.selectOption({ label: 'straight_level_2000m' });
  assert.ok(!sent.includes('replace_track_geometry'));
  const straight = nextPreview();
  await apply.click();
  const onStraight = await straight;
  const level = carbody(onStraight);
  assert.ok(Math.abs(level.origin_in_drawing_frame_meters[0]! - stationMeters) < 1e-9);
  assert.equal(sent.filter((command) => command === 'replace_track_geometry').length, 1);
  assert.ok(Math.abs(level.origin_in_drawing_frame_meters[1]!) < 0.01);
  await pointAtVehicle(onStraight.project_revision);
  const undone = nextPreview();
  await page.getByRole('button', { name: /Undo/ }).click();
  const restored = await undone;
  assert.deepEqual(carbody(restored), curved);
  await pointAtVehicle(restored.project_revision);
});

test('the gauge plot follows a cross-section edit, library replacement and undo', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  const row = page.locator('[data-subject="settings/track_cross_section"]');
  await row.locator('.row-label').click();
  const gauge = page.locator('[data-property="track_gauge_meters"] input');
  const figure = page.getByRole('img', { name: /Nominal gauge/ });
  const plotted = (value: string) => figure.getByText(value, { exact: true }).waitFor();
  const original = await gauge.inputValue();
  await plotted(original);
  await gauge.fill('1.5');
  await gauge.press('Enter');
  await plotted('1.5');

  await row.locator('.row-toggle[aria-expanded="false"]').click();
  const replace = page.locator('[data-row="replace_track_cross_section"]');
  const apply = replace.getByRole('button', { name: /Apply/ });
  assert.equal(await apply.isDisabled(), true);
  await replace.getByRole('combobox').selectOption({ label: 'standard_gauge' });
  assert.equal(await gauge.inputValue(), '1.5');
  await apply.click();
  await plotted(original);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await plotted('1.5');
});
