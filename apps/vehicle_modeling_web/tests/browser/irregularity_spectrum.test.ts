import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('generate a spectrum, edit its full-width seed and navigate from a warning and a refusal', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  const irregularity = page.locator('[data-subject="settings/track_irregularity"]');
  await irregularity.locator('.row-label').click();
  await page.getByRole('combobox', { name: /Action 操作/ }).selectOption('generate_track_irregularity');
  const choose = page.locator('form[data-command="generate_track_irregularity"]');
  await choose.getByRole('combobox').selectOption('erri_b176_low');
  await choose.getByRole('button', { name: /Apply/ }).click();

  await choose.getByRole('status').filter({ hasText: /ERRI/i }).waitFor();
  await irregularity.locator('.row-toggle').click();
  const parameters = page.locator('[data-subject="settings/spectrum_parameters"]');
  const alignment = page.locator('[data-subject="settings/alignment"] .row-label');
  const curve = page.locator('figure polyline');
  await alignment.click();
  await curve.waitFor();
  const before = await curve.getAttribute('points');
  assert.ok(before);
  const channels = await page.locator('figure p').innerText();
  assert.match(channels, /Alignment/);
  assert.match(channels, /Longitudinal level/);
  assert.doesNotMatch(channels, /Gauge narrowing|Cross level/);

  await parameters.locator('.row-label').click();
  const seed = page.locator('[data-property="realization_seed"] input');
  const decimal = '18446744073709551615';
  await seed.fill(decimal);
  await seed.press('Enter');
  await alignment.click();
  await page.waitForFunction((old) => {
    const points = document.querySelector('figure polyline')?.getAttribute('points');
    return points && points !== old;
  }, before);
  await page.getByRole('banner').getByRole('button', { name: 'Save 保存', exact: true }).click();
  const dialog = page.getByRole('dialog');
  await dialog.getByRole('textbox').fill('spectrum_example');
  await dialog.locator('button[type="submit"]').click();
  await dialog.waitFor({ state: 'hidden' });
  const saved = JSON.parse(await readFile(join(directory, 'spectrum_example.vehicle_project.json'), 'utf8'));
  assert.equal(saved.run.track.irregularity.spectrum.realization_seed, decimal);

  await page.getByRole('button', { name: /Check passed/, expanded: false }).getByLabel('Warnings 提醒 1', { exact: true }).waitFor();
  const warning = (await openMessages(page)).getByRole('button', { name: /Warning 提醒.*2000 m.*200 m.*在 2000 m 的激励范围内，.*每 200 m 重复一次/ });
  await warning.click();
  await page.locator('[data-property="frequency_count"] input:focus').waitFor();
  await page.locator('[data-subject="sequence/spectrum/components/0"] [aria-current="true"]').waitFor();
  const wavelength = page.locator('[data-property="minimum_wavelength_meters"] input');
  await wavelength.fill('0');
  await wavelength.press('Enter');
  await page.getByRole('button', { name: /Check failed/, expanded: false }).waitFor();
  await parameters.locator('.row-label').click();
  await (await openMessages(page)).getByRole('button', { name: /maximum_cycles_per_meter/ }).click();
  await page.waitForFunction(() => document.activeElement?.closest('[data-property]')?.getAttribute('data-property') === 'minimum_wavelength_meters');
  assert.equal(await wavelength.inputValue(), '0');
});
