// From apps/vehicle_modeling_web: npm run generate:thumbnails -- <modelling service executable>
// A private server with an empty projects folder takes the examples from the
// library. Only the PNGs go into public/, never the renderer or the examples.
import { mkdir, mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { chromium } from 'playwright-core';
import { build } from 'vite';

import { readProjectStartingPointCatalogue } from '../server/read_project_starting_point_catalogue.ts';
import { bundledDataRoot } from '../server/vehicle_modeling_server_command_line.ts';
import { startVehicleModelingHttpServer } from '../server/vehicle_modeling_http_server.ts';

const service = process.argv[2];
if (!service) throw new Error('usage: npm run generate:thumbnails -- <modelling service executable>');
const startingPoints = await readProjectStartingPointCatalogue(resolve('project_starting_point_catalogue.json'), bundledDataRoot);
const directory = await mkdtemp(join(tmpdir(), 'orvd-thumbnails-'));
const staticDirectory = join(directory, 'web');

try {
  await build({
    configFile: false, publicDir: false, logLevel: 'silent',
    build: {
      outDir: staticDirectory,
      lib: { entry: 'scripts/draw_starting_point_thumbnails.ts', formats: ['es'], fileName: () => 'draw.js' },
    },
  });
  await writeFile(join(staticDirectory, 'index.html'), '<!doctype html><title>Starting points</title>');
  const server = await startVehicleModelingHttpServer({
    servicePath: resolve(service), dataRoot: bundledDataRoot, vehicleProjectsDirectory: directory,
    startingPoints, staticDirectory, host: '127.0.0.1', port: 0, terminal: null,
  }, reason => { throw new Error(reason); });
  try {
    const browser = await chromium.launch({ channel: 'chrome', args: ['--enable-unsafe-swiftshader'] });
    try {
      const page = await browser.newPage();
      await page.goto(`http://127.0.0.1:${server.port}/`);
      const images = await page.evaluate(async path => {
        const drawing: typeof import('./draw_starting_point_thumbnails.ts') = await import(path);
        return drawing.drawThumbnails();
      }, '/draw.js');
      const output = resolve('public/starting-points');
      await mkdir(output, { recursive: true });
      for (const [filename, png] of images) {
        await writeFile(join(output, filename), png, 'base64');
        console.log(filename);
      }
    } finally {
      await browser.close();
    }
  } finally {
    await server.close();
  }
} finally {
  await rm(directory, { recursive: true, force: true });
}
