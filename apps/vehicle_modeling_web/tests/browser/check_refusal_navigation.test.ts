import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import { modelingBrowser, openMessages } from './modeling_browser.ts';

test('both check lists navigate located refusals and show unlocated reasons as text', async (t) => {
  const { directory, page, origin } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  const template = new URL(`../../project_templates/${file}`, import.meta.url);
  const project = JSON.parse(await readFile(template, 'utf8'));
  const [body] = project.model.initial_state.free_bodies;
  body.rotation_reference_from_body.w = 2;
  project.run.gravitational_acceleration_meters_per_second_squared = 0;
  await writeFile(join(directory, file), JSON.stringify(project));

  await page.goto(`${origin}/?project=single_body`);
  const emptyView = page.locator('.no-drawing .check-refusals');
  await emptyView.waitFor();

  await page.locator('[data-row="globals"] .row-label').click();
  for (const fromMenu of [true, false]) {
    const settings = page.locator('[data-subject="settings/gravity"] .row-label');
    if (!fromMenu) await settings.click();
    const list = fromMenu ? (await openMessages(page)).locator('.check-refusals') : emptyView;
    if (fromMenu) assert.deepEqual(await list.getByRole('listitem').allTextContents(), await emptyView.getByRole('listitem').allTextContents());
    const plain = list.getByRole('listitem').filter({ hasText: 'magnitude must be finite and positive' });
    assert.equal(await plain.getByRole('button').count(), 0);
    assert.match(await plain.innerText(), /重力加速度必须是有限的正数，现在是 0\.000000 m\/s²/);
    await plain.click();
    if (fromMenu) {
      assert.ok(await page.getByRole('button', { name: 'Expand properties 展开属性' }).isVisible());
    } else {
      assert.equal(await settings.getAttribute('aria-current'), 'true');
      await page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' }).click();
      await page.locator('.creation-form [data-property="name"] input').fill('unfinished_body');
      await page.getByRole('button', { name: 'Collapse properties 收起属性' }).click();
    }

    const located = list.getByRole('button', { name: /must be a unit quaternion/ });
    assert.ok((await located.innerText()).includes(`Rigid body 刚体 ${body.body_name}`));
    assert.match(await located.innerText(), /初始姿态必须是单位四元数/);
    await located.click();
    await page.locator(`[data-element="rigid_body:${body.body_name}"] [aria-current="true"]`).waitFor();
    await page.locator('[data-property="initial_state.rotation_reference_from_body"] input:focus').waitFor();
    assert.equal(await page.locator('form.creation-form').count(), 0);
  }
});

test('mass and inertia refusals focus the field that can correct the body', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(origin);
  await page.getByRole('button', { name: /Single rigid body/ }).click();
  await page.locator('[data-element="rigid_body:body"] .row-label').click();
  for (const [name, invalid, reason] of [
    ['mass_kilograms', '0', /finite positive mass/],
    ['inertia_moments_about_center_of_mass_kilogram_square_meters', '0', /finite positive moments/],
    ['inertia_products_about_center_of_mass_kilogram_square_meters', '1', /inertia tensor.*not positive definite/],
  ] as const) {
    const field = page.locator(`[data-property="${name}"] input`).first();
    const original = await field.inputValue();
    await field.fill(invalid);
    await field.press('Enter');
    await page.getByRole('button', { name: /Check failed/ }).waitFor();
    await (await openMessages(page)).getByRole('button', { name: reason }).click();
    await page.locator(`[data-property="${name}"] input:focus`).waitFor();
    await field.fill(original);
    await field.press('Enter');
    await page.getByRole('button', { name: /Check passed/ }).waitFor();
  }
});
