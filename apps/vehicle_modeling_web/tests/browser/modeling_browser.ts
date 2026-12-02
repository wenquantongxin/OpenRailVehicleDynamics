import assert from 'node:assert/strict';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import type { TestContext } from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { build } from 'vite';

import { readProjectStartingPointCatalogue } from '../../server/read_project_starting_point_catalogue.ts';
import { startVehicleModelingHttpServer } from '../../server/vehicle_modeling_http_server.ts';
import { bundledDataRoot, bundledCrossSectionsDirectory, bundledTrackGeometriesDirectory } from '../../server/vehicle_modeling_server_command_line.ts';

export async function modelingBrowser(t: TestContext, crossSectionsDirectory = bundledCrossSectionsDirectory) {
  const servicePath = process.argv[2];
  assert.ok(servicePath, 'usage: npm run test:browser -- <service executable>');
  const directory = await mkdtemp(join(tmpdir(), 'orvd-modeling-browser-'));
  t.after(() => rm(directory, { recursive: true, force: true }));
  const staticDirectory = join(directory, 'web');
  await build({ logLevel: 'silent', build: { outDir: staticDirectory } });
  const server = await startVehicleModelingHttpServer({
    servicePath: resolve(servicePath), staticDirectory, vehicleProjectsDirectory: directory,
    startingPoints: await readProjectStartingPointCatalogue(fileURLToPath(new URL('../../project_starting_point_catalogue.json', import.meta.url))),
    dataRoot: bundledDataRoot, trackGeometriesDirectory: bundledTrackGeometriesDirectory, crossSectionsDirectory, host: '127.0.0.1', port: 0, terminal: null,
  }, (reason) => assert.fail(reason));
  t.after(() => server.close());
  const browser = await chromium.launch({ channel: 'chrome', args: ['--enable-unsafe-swiftshader'] });
  t.after(() => browser.close());
  return { directory, page: await browser.newPage(), origin: `http://127.0.0.1:${server.port}` };
}
