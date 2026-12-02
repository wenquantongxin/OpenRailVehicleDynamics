import assert from 'node:assert/strict';
import { mkdir } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import { modelingBrowser } from './modeling_browser.ts';

test('select a library dataset, map uploaded station and value columns, then view both gauge curves', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  const save = page.locator('header button[title="Ctrl+S"]');
  await save.click();
  const saveAs = page.getByRole('dialog');
  await saveAs.getByRole('textbox').fill('survey_project');
  await saveAs.locator('button[type="submit"]').click();
  await saveAs.waitFor({ state: 'hidden' });
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_irregularity"] .row-toggle').click();
  const choice = page.locator('[data-row="select_track_irregularity"]');
  await choice.getByRole('combobox').selectOption('erri_low_irregularity');
  await choice.getByRole('button', { name: /Apply/ }).click();
  await page.locator('[data-subject="settings/alignment"] .row-label').click();
  await page.locator('figure p').filter({ hasText: 'Longitudinal level' }).waitFor();
  assert.doesNotMatch(await page.locator('figure p').innerText(), /Gauge narrowing/);
  await page.locator('[data-row="import_irregularity_columns"] .row-label').click();
  const form = page.getByRole('dialog');
  await form.locator('[name="identifier"]').fill('survey');
  for (const [channel, delta] of [['lateral', 1], ['vertical', 2], ['gauge', 3]] as const) {
    const file = { name: channel + '.csv', mimeType: 'text/csv', buffer: Buffer.from(`s,value\n0,0\n${delta},0.003\n4,0\n`) };
    await form.locator(`[name="${channel}_file"]`).setInputFiles(file);
    await form.locator(`[name="${channel}_station"]`).fill('s');
    await form.locator(`[name="${channel}_value"]`).fill('value');
  }
  await form.getByRole('button', { name: /Apply/ }).click();
  await page.locator('[data-subject="settings/track_cross_section"] .row-label').click();
  await page.getByRole('img', { name: /Gauge after narrowing/ }).waitFor();
  assert.equal(await page.locator('figure polyline').count(), 2);
  await page.locator('figure p').filter({ hasText: 'Gauge narrowing' }).waitFor();
  assert.doesNotMatch(await page.locator('figure p').innerText(), /Cross level/);

  await page.locator('[data-subject="settings/track_irregularity"] .row-label').first().click();
  const source = page.locator('[data-property="source"]');
  await source.getByText('imports/survey_data/survey.json', { exact: true }).waitFor();
  await mkdir(join(directory, 'imports', 'survey_data'), { recursive: true });
  await save.click();
  await source.getByText('imports/survey_data_2/survey.json', { exact: true }).waitFor();
});
