import assert from 'node:assert/strict';
import { test } from 'node:test';

import { modelingServerCommandChannel } from '../../src/service/modeling_server_command_channel.ts';
import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('a line built from segments can be plotted, edited by radius and repaired from its refusal', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_geometry"] .row-toggle').click();
  await page.locator('[data-row="curvature_profile"] .row-label').click();
  const table = (name: string) => page.locator(`[data-subject="sequence/curvature_profile/${name}/"] .row-label`);
  await table('segments').click();
  const panel = page.locator('.sequence-editor');
  const form = (name: string) => page.locator(`[data-property="${name}"] input`);
  const setNumber = async (name: string, value: number) => {
    const input = form(name);
    await input.fill(String(value));
    await input.press('Enter');
    await panel.locator('tr.selected').getByRole('cell', { name: String(value), exact: true }).waitFor();
  };
  const append = async (shape: string) => {
    const index = await panel.locator('tbody tr').count();
    await panel.getByRole('combobox').selectOption(shape);
    await panel.getByRole('button', { name: /Append/ }).click();
    await panel.locator('tr.selected').getByRole('button', { name: String(index), exact: true }).waitFor();
  };

  const selectRow = (index: number) => panel.getByRole('button', { name: String(index), exact: true }).click();
  await selectRow(0);
  await setNumber('length_meters', 1000);
  await append('hermite_cubic_blend');
  await setNumber('length_meters', 200);
  await page.locator('[data-property="end_side"] select').selectOption('right_arc');
  await setNumber('end_radius_meters', 600);
  await append('right_arc');
  await setNumber('length_meters', 800);
  const curve = panel.locator('svg polyline');
  await setNumber('radius_meters', 600);
  await curve.waitFor();
  const before = await curve.getAttribute('points');
  assert.ok(before);
  await setNumber('radius_meters', 500);
  await curve.waitFor({ state: 'hidden' });
  await selectRow(1);
  await setNumber('end_radius_meters', 500);
  await page.waitForFunction((old) => {
    const line = document.querySelector('.sequence-editor svg polyline');
    return line && line.getAttribute('points') !== old;
  }, before);
  const plots: unknown[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command') && request.postDataJSON().command === 'get_plot') {
      plots.push(request.postDataJSON().subject);
    }
  });
  await selectRow(2);
  assert.equal(await form('radius_meters').inputValue(), '500');

  const rangeForm = panel.locator('.sequence-range');
  const send = modelingServerCommandChannel(origin);
  const draft = await send('get_outline');
  assert.ok(draft.ok);
  await rangeForm.getByRole('spinbutton', { name: /From/ }).fill('1000');
  await rangeForm.getByRole('spinbutton', { name: /To/ }).fill('1200');
  const sampling = (start: number | null) => page.waitForResponse((response) => {
    if (!response.url().endsWith('/api/command')) return false;
    const request = response.request().postDataJSON();
    return request.command === 'get_plot' && (start === null ? request.range === null : request.range?.[0] === start);
  }).then(async (response) => (await response.json()).result.plot.range);
  const zoomed = sampling(1000);
  await rangeForm.getByRole('button', { name: /Apply/ }).click();
  assert.deepEqual(await zoomed, [1000, 1200]);
  assert.deepEqual(plots, [{ sequence: { group: 'curvature_profile', table: 'segments', index: null } }]);
  const full = sampling(null);
  await rangeForm.getByRole('button', { name: /Full range/ }).click();
  assert.deepEqual(await full, [0, 2000]);
  assert.deepEqual(await send('get_outline'), draft, 'zoom and full range leave the draft and its undo state untouched');

  await setNumber('length_meters', -2);
  await selectRow(0);
  await (await openMessages(page)).getByRole('button', { name: /segment 2 must have positive length/ }).click();
  await page.locator('[data-subject="sequence/curvature_profile/segments/2"] [aria-current="true"]').waitFor();
  assert.equal(await form('length_meters').evaluate((el) => el === document.activeElement), true);
  await setNumber('length_meters', 800);
  await curve.waitFor();
  await append('straight');
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await panel.getByRole('button', { name: '3', exact: true }).waitFor({ state: 'detached' });
  await panel.getByRole('button', { name: '2', exact: true }).waitFor();
});

test('deleting a seam from a library curve and undoing restores its table', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_geometry"] .row-label').click();
  const replacement = page.locator('form[data-command="replace_track_geometry"]');
  await replacement.getByRole('combobox').selectOption({ label: 'r300_centerline_superelevation_1100m' });
  await replacement.getByRole('button', { name: /Apply/ }).click();
  await page.locator('[data-subject="settings/track_geometry"] .row-toggle').click();
  await page.locator('[data-row="curvature_profile"] .row-label').click();
  await page.locator('[data-subject="sequence/curvature_profile/seam_transitions/"] .row-label').click();

  const panel = page.locator('.sequence-editor');
  const rows = panel.locator('tbody tr');
  await rows.last().getByRole('button').click();
  const before = await rows.allTextContents();
  const last = rows.nth(before.length - 1);
  await panel.getByRole('button', { name: /Remove 删除/ }).click();
  await last.waitFor({ state: 'detached' });
  assert.deepEqual(await rows.allTextContents(), before.slice(0, -1));
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await last.waitFor();
  assert.deepEqual(await rows.allTextContents(), before);
});
