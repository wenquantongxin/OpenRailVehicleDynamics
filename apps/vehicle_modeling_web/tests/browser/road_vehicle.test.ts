import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { BoxGeometry, CylinderGeometry, Mesh } from 'three';

import { modelingBrowser, observeRenderedScene, type RenderedCanvas } from './modeling_browser.ts';

test('the road vehicle starting point displays the three VTT bodies and twelve wheels, passes its check and runs', async t => {
  const { page, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  await page.goto(origin);
  const road = page.locator('.open-category').filter({ has: page.getByRole('heading', { name: /道路车辆/ }) });
  await road.getByRole('button', { name: /VTT/ }).click();
  await page.getByRole('button', { name: /Check passed 检查通过/ }).waitFor();

  await page.waitForFunction(() => {
    let bodies = 0, wheels = 0;
    document.querySelector<RenderedCanvas>('.viewport canvas')?.view?.scene.traverseVisible(object => {
      const geometry = (object as Mesh).geometry;
      if (geometry?.type === 'BoxGeometry' || geometry?.type === 'RoundedBoxGeometry') {
        if ((geometry as BoxGeometry).parameters.width === 8.8) ++bodies;
      } else if (geometry?.type === 'CylinderGeometry') {
        const { radiusTop, height } = (geometry as CylinderGeometry).parameters;
        if (radiusTop === 0.5 && height === 0.25) ++wheels;
      }
    });
    return bodies === 3 && wheels === 12;
  });

  const job = page.getByRole('region', { name: 'Job 任务' });
  await job.getByRole('button', { name: 'Run 运行' }).click();
  await job.getByText('Completed', { exact: true }).waitFor();
  const directory = await job.locator('code').innerText();
  assert.equal(await readFile(join(directory, 'COMPLETE'), 'utf8'), '2001 samples\n');
});
