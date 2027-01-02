import assert from 'node:assert/strict';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import type { TestContext } from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium, type Locator, type Page } from 'playwright-core';
import type { Camera, Scene } from 'three';
import { build } from 'vite';

import { readProjectStartingPointCatalogue } from '../../server/read_project_starting_point_catalogue.ts';
import { startVehicleModelingHttpServer } from '../../server/vehicle_modeling_http_server.ts';
import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingServerCommandChannel } from '../../src/service/modeling_server_command_channel.ts';

export type RenderedCanvas = HTMLCanvasElement & { view: { scene: Scene; camera: Camera } };

/** Observe the actual rendered scene and camera using Three's devtools event. */
export async function observeRenderedScene(page: Page) {
  await page.addInitScript(() => {
    const devtools = new EventTarget();
    Object.assign(window, { __THREE_DEVTOOLS__: devtools });
    devtools.addEventListener('observe', (event) => {
      const scene = (event as CustomEvent<Scene>).detail;
      if (scene.isScene) {
        scene.onAfterRender = (renderer, scene, camera) => {
          if (renderer.getRenderTarget() === null) Object.assign(renderer.domElement, { view: { scene, camera } });
        };
      }
    });
  });
}

export async function openMessages(page: Page) {
  await page.getByRole('banner').getByRole('button', { name: /Check (failed|passed)/, expanded: false }).click();
  const panel = page.getByRole('region', { name: 'Messages 消息' });
  await panel.waitFor();
  return panel;
}

export async function editNumber(input: Locator, value: string) {
  await input.fill(value);
  await input.press('Enter');
  await input.and(input.page().locator('input:read-write:not(.changed)')).waitFor();
}

export async function saveProject(page: Page) {
  const saved = page.waitForResponse(response => response.url().endsWith('/api/command') &&
    response.request().postDataJSON().command === 'save_vehicle_project');
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  const answer = await (await saved).json();
  assert.ok(answer.ok, answer.error?.message);
  assert.equal(answer.has_unsaved_changes, false);
}

export async function hasUnsavedChanges(origin: string) {
  const answer = await modelingServerCommandChannel(origin)('get_session');
  assert.ok(answer.ok && answer.session);
  return answer.session.hasUnsavedChanges;
}

export async function modelingBrowser(t: TestContext, dataRoot = bundledDataRoot) {
  const [servicePath, jobCommand, resultCommand] = process.argv.slice(2);
  assert.ok(servicePath, 'usage: npm run test:browser -- <service executable> [job executable] [result executable]');
  const directory = await mkdtemp(join(tmpdir(), 'orvd-modeling-browser-'));
  t.after(() => rm(directory, { recursive: true, force: true }));
  const staticDirectory = join(directory, 'web');
  await build({ logLevel: 'silent', build: { outDir: staticDirectory } });
  const server = await startVehicleModelingHttpServer({
    servicePath: resolve(servicePath), jobCommand: jobCommand && resolve(jobCommand), resultCommand: resultCommand && resolve(resultCommand),
    staticDirectory, vehicleProjectsDirectory: directory,
    startingPoints: await readProjectStartingPointCatalogue(fileURLToPath(new URL('../../project_starting_point_catalogue.json', import.meta.url)), dataRoot),
    dataRoot, host: '127.0.0.1', port: 0, terminal: null,
  }, (reason) => assert.fail(reason));
  t.after(() => server.close());
  const browser = await chromium.launch({ channel: 'chrome', args: ['--enable-unsafe-swiftshader'] });
  t.after(() => browser.close());
  return { directory, page: await browser.newPage(), origin: `http://127.0.0.1:${server.port}` };
}

export async function selectResultChannel(page: Page, table: string, object: string, name: string | RegExp) {
  const root = page.locator(`.result-table[data-table="${table}"]`);
  const group = root.locator(`.result-object[data-object="${object}"]`);
  for (const branch of [root, group]) {
    const button = branch.locator(':scope > .result-branch');
    if (await button.getAttribute('aria-expanded') === 'false') await button.click();
  }
  await group.getByRole('checkbox', { name }).check();
}
