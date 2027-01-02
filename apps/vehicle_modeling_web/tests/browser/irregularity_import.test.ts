import assert from 'node:assert/strict';
import { mkdir, readdir } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { editNumber, hasUnsavedChanges, modelingBrowser } from './modeling_browser.ts';

test('import station and value columns, plot both gauge curves and retain the import through save and undo', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  const save = page.getByRole('banner').getByRole('button', { name: 'Save 保存', exact: true });
  await save.click();
  const saveAs = page.getByRole('dialog');
  await saveAs.getByRole('textbox').fill('survey_project');
  await saveAs.locator('button[type="submit"]').click();
  await saveAs.waitFor({ state: 'hidden' });
  await page.locator('[data-row="track"] .row-label').click();
  const irregularity = page.locator('[data-subject="settings/track_irregularity"]');
  await irregularity.locator('.row-label').click();
  const action = page.getByRole('combobox', { name: /Action 操作/ });
  await action.selectOption('select_track_irregularity');
  const choice = page.locator('form[data-command="select_track_irregularity"]');
  await choice.getByRole('combobox').selectOption('erri_low_irregularity');
  await choice.getByRole('button', { name: /Apply/ }).click();
  await choice.getByRole('status').filter({ hasText: 'erri_low_irregularity' }).waitFor();
  await irregularity.locator('.row-toggle').click();
  await page.locator('[data-subject="settings/alignment"] .row-label').click();
  await page.locator('figure p').filter({ hasText: 'Longitudinal level' }).waitFor();
  assert.doesNotMatch(await page.locator('figure p').innerText(), /Gauge narrowing/);
  await irregularity.locator('.row-label').click();
  await action.selectOption('import_irregularity_columns');
  const form = page.locator('form[data-command="import_irregularity_columns"]');
  await form.locator('[name="identifier"]').fill('survey');
  for (const [channel, delta] of [['lateral', 1], ['vertical', 2], ['gauge', 3]] as const) {
    const file = { name: channel + '.csv', mimeType: 'text/csv', buffer: Buffer.from(`s,value\n0,0\n${delta},0.003\n4,0\n`) };
    await form.locator(`[name="${channel}_file"]`).setInputFiles(file);
    await form.locator(`[name="${channel}_station"]`).fill('s');
    await form.locator(`[name="${channel}_value"]`).fill('value');
  }
  await form.getByRole('button', { name: /Apply/ }).click();
  await form.getByRole('status').filter({ hasText: 'survey' }).waitFor();
  await page.locator('[data-subject="settings/track_cross_section"] .row-label').click();
  await page.getByRole('img', { name: /Gauge after narrowing/ }).waitFor();
  assert.equal(await page.locator('figure polyline').count(), 2);
  await page.locator('figure p').filter({ hasText: 'Gauge narrowing' }).waitFor();
  assert.doesNotMatch(await page.locator('figure p').innerText(), /Cross level/);

  await irregularity.locator('.row-label').click();
  const source = page.locator('[data-property="source"]');
  await source.getByText('imports/survey_data/survey.json', { exact: true }).waitFor();
  await page.getByRole('button', { name: /Save as/ }).click();
  await saveAs.getByRole('textbox').fill('invalid name');
  await saveAs.locator('button[type="submit"]').click();
  await saveAs.locator('input[aria-invalid="true"]').waitFor();
  assert.match(await saveAs.innerText(), /vehicle project name/);
  assert.ok(!(await readdir(directory)).includes('imports'));
  await saveAs.getByRole('button', { name: /Cancel/ }).click();
  await mkdir(join(directory, 'imports', 'survey_data'), { recursive: true });
  await save.click();
  const manifest = 'imports/survey_data_2/survey.json';
  await source.getByText(manifest, { exact: true }).waitFor();

  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const duration = page.locator('[data-property="duration_seconds"] input');
  const originalDuration = await duration.inputValue();
  const passed = page.getByRole('button', { name: /Check passed 检查通过/ });
  const stale = page.locator('.stale-badge');
  const requireCurrent = async (seconds: string) => {
    await page.locator(`[data-property="duration_seconds"] input[value="${seconds}"]`).waitFor();
    assert.equal(await hasUnsavedChanges(origin), seconds !== originalDuration);
    assert.ok(await passed.isVisible());
    assert.equal(await stale.isVisible(), false);
  };

  await editNumber(duration, '2');
  await requireCurrent('2');
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await requireCurrent(originalDuration);
  await page.getByRole('button', { name: /Redo 重做/ }).click();
  await requireCurrent('2');
});

test('a refused manifest import keeps its files for retry, and clearing the source can be undone', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.locator('.template-choice').getByRole('button', { name: /GZ18/ }).click();
  await page.locator('[data-row="track"] .row-label').click();
  await page.locator('[data-subject="settings/track_irregularity"] .row-label').click();
  const source = page.locator('[data-property="source"]');
  await source.getByText(/None.*无/).waitFor();
  const action = page.getByRole('combobox', { name: /Action 操作/ });
  await action.selectOption('import_irregularity_manifest');
  const form = page.locator('form[data-command="import_irregularity_manifest"]');
  const library = join(bundledDataRoot, 'track_library', 'irregularities');
  const manifest = form.locator('[name="manifest"]');
  const series = form.locator('[name="series"]');
  const lateral = join(library, 'series', 'erri_low_lateral.json');
  const vertical = join(library, 'series', 'erri_low_vertical.json');
  await manifest.setInputFiles(join(library, 'erri_low_irregularity.json'));
  await series.setInputFiles(lateral);
  await form.getByRole('button', { name: /Apply/ }).click();
  await form.getByRole('alert').filter({ hasText: 'missing series file: erri_low_vertical.json' }).waitFor();
  assert.equal(await action.inputValue(), 'import_irregularity_manifest');
  assert.match(await manifest.inputValue(), /erri_low_irregularity\.json$/);
  assert.match(await series.inputValue(), /erri_low_lateral\.json$/);
  await source.getByText(/None.*无/).waitFor();

  await series.setInputFiles([lateral, vertical]);
  await form.getByRole('button', { name: /Apply/ }).click();
  const imported = source.getByText(/imports\/.*erri_low_irregularity\.json$/);
  await imported.waitFor();
  await form.getByRole('status').filter({ hasText: 'erri_low_irregularity' }).waitFor();
  assert.equal(await form.getByRole('alert').count(), 0);
  assert.equal(await manifest.inputValue(), '');
  assert.equal(await series.inputValue(), '');

  await action.selectOption('select_track_irregularity');
  const choice = page.locator('form[data-command="select_track_irregularity"]');
  await choice.getByRole('combobox').selectOption('none:');
  await choice.getByRole('button', { name: /Apply/ }).click();
  await source.getByText(/None.*无/).waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await imported.waitFor();
});
