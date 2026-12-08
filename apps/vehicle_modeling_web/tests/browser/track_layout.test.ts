import assert from 'node:assert/strict';
import { cp, mkdtemp, readdir, readFile, rm, symlink, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { basename, join, resolve } from 'node:path';
import { test, type TestContext } from 'node:test';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';

async function copyTrackLibrary(t: TestContext) {
  const root = await mkdtemp(join(tmpdir(), 'orvd-track-'));
  t.after(() => rm(root, { recursive: true, force: true }));
  await cp(join(bundledDataRoot, 'track_library'), join(root, 'track_library'), { recursive: true });
  await symlink(join(bundledDataRoot, 'vehicle_library'), join(root, 'vehicle_library'));
  return root;
}

test('the last starting point is reachable at both window sizes and IRW opens with its default line and section', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  const card = page.getByRole('region', { name: 'New or open' });
  const last = card.locator('.open-choice').last();
  for (const size of [{ width: 1727, height: 880 }, { width: 1024, height: 400 }]) {
    await page.setViewportSize(size);
    if (size.width === 1024) await page.getByRole('button', { name: /New \/ Open/ }).click();
    await last.scrollIntoViewIfNeeded();
    const bounds = await card.boundingBox();
    assert.ok(bounds && bounds.y >= 0 && bounds.y + bounds.height <= size.height);
    if (size.width === 1024) assert.ok(await card.locator('.open-columns').evaluate((area) => area.scrollTop > 0));
    const open = page.waitForRequest((request) => request.url().endsWith('/api/command') && request.postDataJSON().command === 'new_project_from_example');
    await card.locator('.open-choice').filter({ hasText: 'IRW' }).click();
    const { run_template_path } = (await open).postDataJSON();
    const { run } = JSON.parse(await readFile(run_template_path, 'utf8'));
    assert.equal(basename(run.track.geometry.data_file), 'straight_level_2000m.json');
    assert.equal(basename(run.track.cross_section.data_file), 'standard_gauge.json');
    await card.waitFor({ state: 'hidden' });
    await page.getByRole('banner').getByText('IRW', { exact: true }).waitFor();
  }
});

test('replacing the section with another rail reports the datum and accepts the value for that rail', async (t) => {
  const files = await copyTrackLibrary(t);
  const sections = join(files, 'track_library/cross_sections');
  const section = JSON.parse(await readFile(join(sections, 'standard_gauge.json'), 'utf8'));
  const profile = JSON.parse(await readFile(resolve(sections, section.rail_profile_path), 'utf8'));
  await writeFile(join(files, 'track_library/rail_profiles/other.json'), JSON.stringify({ ...profile, profile_identifier: 'other_rail' }));
  await writeFile(join(sections, 'other.json'), JSON.stringify({ ...section, rail_profile_path: '../rail_profiles/other.json' }));

  const { page, origin } = await modelingBrowser(t, files);
  await page.goto(origin);
  await page.getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_cross_section"] .row-label').click();
  const replace = page.locator('form[data-command="replace_track_cross_section"]');
  await replace.getByRole('combobox').selectOption({ label: 'other' });
  await replace.getByRole('button', { name: /Apply/ }).click();
  await replace.getByRole('status').filter({ hasText: 'other' }).waitFor();
  await page.getByRole('button', { name: /Check failed/ }).waitFor();
  const refusal = (await openMessages(page)).getByRole('button', { name: /rail vertical datum/ });
  await refusal.click();
  const datumProfile = page.locator('[data-property="rail_profile_identifier"]');
  await datumProfile.getByText(profile.profile_identifier, { exact: true }).waitFor();
  const offset = page.locator('[data-property="rail_profile_reference_vertical_offset_meters"] input');
  const value = await offset.inputValue();
  await offset.fill('');
  await offset.fill(value);
  await offset.press('Enter');
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();
  await datumProfile.getByText('other_rail', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await openMessages(page);
  await refusal.waitFor();
});

test('choosing a curve places the vehicle on it and a confirmed replacement takes one undo', async (t) => {
  const root = await copyTrackLibrary(t);
  const geometries = join(root, 'track_library/geometries');
  const curve = 'r300_centerline_superelevation_1100m';
  const curveFile = join(geometries, curve + '.json');
  const geometry = JSON.parse(await readFile(curveFile, 'utf8'));
  // Start the line at -300 m so the bodies near station zero occupy its canted curve.
  await writeFile(curveFile, JSON.stringify({ ...geometry, start_track_station_meters: -300 }));
  const { page, origin } = await modelingBrowser(t, root);
  await page.goto(origin);
  const nextPreview = () => page.waitForResponse((response) =>
    response.url().endsWith('/api/command') && response.request().postDataJSON()?.command === 'get_preview')
    .then(async (response) => (await response.json()).result.preview);
  const first = nextPreview();
  await page.getByRole('button', { name: /GZ18/ }).click();
  const defaultPreview = await first;
  const [x, y, z] = defaultPreview.path_frames.at(-1).origin;
  assert.ok(x === 2000 && y === 0 && z === 0);
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_geometry"] .row-label').click();
  const replace = page.locator('form[data-command="replace_track_geometry"]');
  const length = page.locator('[data-property="length_meters"]');
  await length.getByText('2000', { exact: true }).waitFor();
  const replacement = replace.getByRole('combobox');
  const apply = replace.getByRole('button', { name: /Apply/ });
  const files = await readdir(geometries, { withFileTypes: true });
  await replacement.waitFor();
  assert.deepEqual(await replacement.locator('option:not(:disabled)').allTextContents(),
    files.filter((file) => file.isFile() && file.name.endsWith('.json')).map((file) => basename(file.name, '.json')).sort());
  await replacement.selectOption({ label: curve });
  const placed = nextPreview();
  await apply.click();
  const beforeEdit = await placed;
  await replace.getByRole('status').filter({ hasText: curve }).waitFor();
  await length.getByText('1100', { exact: true }).waitFor();
  assert.ok(beforeEdit.path_frames.some((p: { origin: number[] }) => Math.abs(p.origin[1]!) > 1));
  const canvas = page.locator('canvas');
  const pointAtVehicle = async () => {
    const box = await canvas.boundingBox();
    assert.ok(box);
    // In the side view the carbody shell lies above the gap over the running gear.
    await page.mouse.move(box.x + box.width / 2, box.y + box.height * 0.43);
    await page.locator('.hover-label:visible').filter({ hasText: 'Rigid body · carbody' }).waitFor();
  };
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  await pointAtVehicle();
  await page.locator('[data-subject="settings/track_geometry"] .row-label').click();
  await page.locator('[data-property="station_node_spacing_meters"] input').waitFor();
  assert.equal(await page.locator('[data-property="start_track_station_meters"]').count(), 0);
  await page.locator('[data-element="rigid_body:carbody"] .row-label').click();
  const station = page.getByRole('textbox', { name: /Station 里程/ });
  const stationMeters = 1;
  await station.fill(String(stationMeters));
  const moved = nextPreview();
  await station.press('Enter');
  const body = (preview: { rigid_bodies: { element: { name: string }; origin_in_drawing_frame_meters: number[]; rotation_drawing_from_body: number[][] }[] }, name: string) =>
    preview.rigid_bodies.find((entry) => entry.element.name === name)!;
  const onCurve = await moved;
  const curved = body(onCurve, 'carbody');
  assert.notDeepEqual(curved, body(beforeEdit, 'carbody'));
  assert.deepEqual(body(onCurve, 'front_bogie_frame'), body(beforeEdit, 'front_bogie_frame'));
  assert.ok(Math.abs(curved.origin_in_drawing_frame_meters[1]!) > 1);
  assert.ok(Math.abs(curved.rotation_drawing_from_body[2]![1]!) > 0.05);
  await page.locator('[data-subject="settings/track_geometry"] .row-label').click();
  await pointAtVehicle();
  await page.locator('.legend').getByText('网格：线路坐标系', { exact: true }).waitFor();
  await page.getByRole('img', { name: 'World axes 世界坐标轴' }).waitFor();
  for (const preset of ['Plan 俯视', 'Side 侧视']) {
    await page.getByRole('button', { name: preset }).click();
    await page.waitForFunction((plan) => {
      const labels = [...document.querySelectorAll('.world-axes text')];
      const position = (axis: string) => labels.find((label) => label.textContent === axis)!.getBoundingClientRect();
      const x = position('+X'), y = position('+Y'), z = position('+Z');
      // In plan +X points right and +Y down. From the left side +X points left and +Z down.
      return plan ? x.left > z.right && y.top > z.bottom && Math.abs(x.top - z.top) < 1
        : x.right < y.left && z.top > y.bottom && Math.abs(y.right + y.left - z.right - z.left) < 1;
    }, preset === 'Plan 俯视');
  }
  const sent: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) sent.push(request.postDataJSON().command);
  });
  assert.equal(await replacement.inputValue(), '');
  assert.equal(await apply.isDisabled(), true);
  await replacement.focus();
  await replacement.press('ArrowUp');
  await replacement.selectOption({ label: 'straight_level_2000m' });
  assert.ok(!sent.includes('replace_track_geometry'));
  const straight = nextPreview();
  await apply.click();
  const onStraight = await straight;
  const level = body(onStraight, 'carbody');
  assert.ok(Math.abs(level.origin_in_drawing_frame_meters[0]! - stationMeters) < 1e-9);
  await length.getByText('2000', { exact: true }).waitFor();
  assert.equal(sent.filter((command) => command === 'replace_track_geometry').length, 1);
  assert.ok(Math.abs(level.origin_in_drawing_frame_meters[1]!) < 0.01);
  await pointAtVehicle();
  const undone = nextPreview();
  await page.getByRole('button', { name: /Undo/ }).click();
  const restored = await undone;
  assert.deepEqual(body(restored, 'carbody'), curved);
  await length.getByText('1100', { exact: true }).waitFor();
  await pointAtVehicle();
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
  const svg = await figure.elementHandle();
  // Read the gauge from the plotted line using two labelled heights on the vertical axis.
  const plotted = (value: string) => page.waitForFunction(({ svg, value }) => {
    const trace = svg!.querySelector('polyline');
    const [a, b] = svg!.querySelectorAll<SVGTextElement>('.plot-grid text[dominant-baseline]');
    if (!trace || !a || !b) return false;
    const fraction = (trace.points.getItem(0).y - Number(a.getAttribute('y'))) /
      (Number(b.getAttribute('y')) - Number(a.getAttribute('y')));
    const gauge = Number(a.textContent) + fraction * (Number(b.textContent) - Number(a.textContent));
    return Math.abs(gauge - Number(value)) < 1e-6;
  }, { svg, value });
  const original = await gauge.inputValue();
  assert.equal(original, '1.435');
  await plotted(original);
  await gauge.fill('1.5');
  await gauge.press('Enter');
  await plotted('1.5');

  const replace = page.locator('form[data-command="replace_track_cross_section"]');
  const apply = replace.getByRole('button', { name: /Apply/ });
  assert.equal(await apply.isDisabled(), true);
  await replace.getByRole('combobox').selectOption({ label: 'standard_gauge' });
  assert.equal(await gauge.inputValue(), '1.5');
  await apply.click();
  await plotted(original);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await plotted('1.5');
});
