import assert from 'node:assert/strict';
import { readdir } from 'node:fs/promises';
import { basename } from 'node:path';
import { test } from 'node:test';

import { bundledTrackGeometriesDirectory } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser } from './modeling_browser.ts';

test('choosing a curve places the vehicle on it and a confirmed replacement takes one undo', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  const template = page.locator('.template-choice').filter({ has: page.getByRole('button', { name: /GZ18/ }) });
  const library = template.getByRole('combobox');
  await library.waitFor();
  const files = await readdir(bundledTrackGeometriesDirectory, { withFileTypes: true });
  assert.equal(await library.locator('option').count(), files.filter((file) => file.isFile() && file.name.endsWith('.json')).length);
  assert.equal(basename(await library.inputValue()), 'straight_level_2000m.json');
  await library.selectOption({ label: 'r300_centerline_superelevation_1100m' });
  const nextPreview = () => page.waitForResponse((response) =>
    response.url().endsWith('/api/command') && response.request().postDataJSON()?.command === 'get_preview')
    .then(async (response) => (await response.json()).result.preview);
  const first = nextPreview();
  await template.getByRole('button').click();
  const initial = await first;
  assert.ok(initial.track_centerline_meters.some((p: number[]) => Math.abs(p[1]!) > 1));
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
