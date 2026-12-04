import assert from 'node:assert/strict';
import { copyFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('a method change exposes its parameters and a budget refusal focuses the run budget', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  await copyFile(new URL(`../../../../tools/vehicle_modeling_service/project_templates/${file}`, import.meta.url), join(directory, file));
  await page.goto(`${origin}/?project=single_body`);
  await page.locator('[data-row="globals"] .row-label').click();
  await page.locator('[data-subject="settings/simulation_settings"] .row-label').click();
  const method = page.locator('[data-property="method"] select');
  await method.selectOption('newmark');
  assert.equal(await page.locator('[data-property="step_size_seconds"] input').inputValue(), '0.0000125');
  const duration = page.locator('[data-property="duration_seconds"] input');
  await duration.fill('20');
  await duration.press('Enter');
  const refusal = (await openMessages(page)).getByRole('button', { name: /1600000 internal steps/ });
  await refusal.click();
  assert.equal(await page.locator('.stale-badge').count(), 0);
  const budget = page.locator('[data-property="maximum_internal_steps_per_advance"] input:focus');
  assert.equal(await budget.inputValue(), '1000000');
  await budget.fill('1600000');
  await budget.press('Enter');
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  assert.equal(await method.inputValue(), 'newmark');
});
