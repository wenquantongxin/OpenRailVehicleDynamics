import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

test('both check lists navigate located refusals and show unlocated reasons as text', async (t) => {
  const { directory, page, origin } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  const template = new URL(`../../../../tools/vehicle_modeling_service/project_templates/${file}`, import.meta.url);
  const project = JSON.parse(await readFile(template, 'utf8'));
  const [body] = project.initial_state.free_bodies;
  body.rotation_reference_from_body.w = 2;
  project.gravitational_acceleration_meters_per_second_squared = 0;
  await writeFile(join(directory, file), JSON.stringify(project));

  await page.goto(`${origin}/?project=single_body`);
  const emptyView = page.locator('.no-drawing .check-refusals');
  const messages = page.getByRole('region', { name: 'Messages' }).locator('.check-refusals');
  await emptyView.waitFor();
  assert.deepEqual(await emptyView.getByRole('listitem').allTextContents(), await messages.getByRole('listitem').allTextContents());

  await page.locator('[data-row="globals"] .row-label').click();
  for (const list of [messages, emptyView]) {
    const settings = page.locator('[data-subject="settings/gravity"] .row-label');
    await settings.click();
    const plain = list.getByRole('listitem').filter({ hasText: 'magnitude must be finite and positive' });
    assert.equal(await plain.getByRole('button').count(), 0);
    await plain.click();
    assert.equal(await settings.getAttribute('aria-current'), 'true');

    const located = list.getByRole('button', { name: /must be a unit quaternion/ });
    assert.ok((await located.innerText()).includes(`Rigid body 刚体 ${body.body_name}`));
    await located.click();
    await page.locator(`[data-element="rigid_body:${body.body_name}"] [aria-current="true"]`).waitFor();
    await page.locator('[data-property="initial_state.rotation_reference_from_body"] input:focus').waitFor();
  }
});
