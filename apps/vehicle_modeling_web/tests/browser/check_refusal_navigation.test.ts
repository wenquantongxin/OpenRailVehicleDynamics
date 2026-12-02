import assert from 'node:assert/strict';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { test } from 'node:test';
import { chromium } from 'playwright-core';
import { build } from 'vite';

import { startVehicleModelingHttpServer } from '../../server/vehicle_modeling_http_server.ts';

test('both check lists select and focus a located refusal and show an unlocated reason as text', async (t) => {
  const servicePath = process.argv[2];
  assert.ok(servicePath, 'usage: npm run test:browser -- <service executable>');
  const directory = await mkdtemp(join(tmpdir(), 'orvd-refusal-navigation-'));
  t.after(() => rm(directory, { recursive: true, force: true }));

  const file = 'single_body.vehicle_project.json';
  const template = new URL(`../../../../tools/vehicle_modeling_service/project_templates/${file}`, import.meta.url);
  const project = JSON.parse(await readFile(template, 'utf8'));
  const [body] = project.initial_state.free_bodies;
  body.rotation_reference_from_body.w = 2;
  project.gravitational_acceleration_meters_per_second_squared = 0;
  await writeFile(join(directory, file), JSON.stringify(project));

  const staticDirectory = join(directory, 'web');
  await build({ logLevel: 'silent', build: { outDir: staticDirectory } });
  const server = await startVehicleModelingHttpServer({
    servicePath: resolve(servicePath), staticDirectory, vehicleProjectsDirectory: directory,
    startingPoints: [], host: '127.0.0.1', port: 0, terminal: null,
  }, (reason) => assert.fail(reason));
  t.after(() => server.close());
  const browser = await chromium.launch({ channel: 'chrome', args: ['--enable-unsafe-swiftshader'] });
  t.after(() => browser.close());
  const page = await browser.newPage();
  await page.goto(`http://127.0.0.1:${server.port}/?project=single_body`);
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
