import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page } from 'playwright-core';

import { modelingBrowser } from './modeling_browser.ts';

async function selectFrontBogie(page: Page, prefix: string) {
  const address = prefix + 'front_bogie_frame';
  await page.getByRole('searchbox').fill('front_bogie_frame');
  await page.locator(`[data-element="rigid_body:${address}"] .row-label`).click();
  await page.locator('.selection-name').filter({ hasText: address }).waitFor();
}

test('edits to the example files are used for both new and imported trains', async (t) => {
  const { directory, page, origin } = await modelingBrowser(t);
  const start = page.getByRole('region', { name: 'New or open' });
  const exampleDirectory = join(directory, 'examples/vehicle_library/gz18');
  const singleCar = join(exampleDirectory, 'subsystem.json');
  const showStart = page.getByRole('button', { name: /New \/ Open/ });
  const mass = page.locator('[data-property="mass_kilograms"] input');
  const station = page.locator('[data-property="initial_state.position_meters"] input').first();
  const save = page.getByRole('button', { name: 'Save 保存', exact: true });
  const unsaved = page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true });
  async function saveExample() {
    await unsaved.waitFor();
    await save.click();
    await unsaved.waitFor({ state: 'hidden' });
  }
  async function checkTrain(prefix: string) {
    for (const [index, meters] of [7.85, -15, -39.35].entries()) {
      await selectFrontBogie(page, `${prefix}car_${index + 1}/`);
      assert.equal(await mass.inputValue(), '8950');
      assert.equal(Number(await station.inputValue()), meters);
    }
  }

  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  await start.locator('.open-choice').last().waitFor();
  const gz18 = 'Bogie vehicle with rigid wheelsets 刚性轮对转向架车辆';
  const train = 'Three-car train 三车编组';
  const railExamples = [gz18, train, 'Bogie vehicle with independently rotating wheels 独立旋转车轮转向架车辆'];
  const vtt = 'Three-module virtual track train 三模块虚拟轨道列车';
  const cards = start.locator('.open-choice .choice-title');
  const catalogue = JSON.parse(await readFile(new URL('../../project_starting_point_catalogue.json', import.meta.url), 'utf8'));
  const titles = catalogue.starting_points.map(({ title }: { title: { en: string; zh: string } }) => `${title.en} ${title.zh}`);
  assert.deepEqual((await cards.allTextContents()).sort(), titles.sort());
  await start.getByLabel(/File on server/).fill(join(exampleDirectory, 'consists/three_car.json'));
  await start.getByRole('button', { name: 'Open file 打开文件' }).click();
  await selectFrontBogie(page, 'car_2/');
  assert.equal(await station.inputValue(), '-15.750000000000002');
  await station.fill('-15');
  await station.press('Enter');
  await saveExample();

  await showStart.click();
  await start.getByLabel(/File on server/).fill(singleCar);
  await start.getByRole('button', { name: 'Open file 打开文件' }).click();
  await selectFrontBogie(page, '');
  assert.equal(await page.getByRole('banner').locator('.edited-name').innerText(), singleCar);
  assert.equal(await page.locator('canvas, .check-chip').count(), 0);
  assert.ok(await save.isEnabled());
  assert.equal(await mass.inputValue(), '8900');
  await mass.fill('8950');
  await mass.press('Enter');
  await saveExample();

  await showStart.click();
  await start.locator('.open-choice').filter({ hasText: train }).click();
  await page.getByRole('button', { name: /Save as 另存为/ }).waitFor();
  await checkTrain('');
  await page.getByRole('searchbox').fill('');
  await showStart.click();
  await start.getByRole('button', { name: /Empty rail project/ }).click();
  await page.locator('header .edited-name').filter({ hasText: 'empty_rail' }).waitFor();
  await page.locator('[data-row="subsystems"]').getByRole('button', { name: 'Add instance 添加实例' }).click();
  const dialog = page.getByRole('dialog', { name: 'Add instance' });
  await dialog.getByLabel('Name 名称').fill('train');
  await dialog.getByLabel('Source 来源').selectOption('example');
  const definition = dialog.getByLabel('Definition 定义');
  assert.deepEqual(await definition.locator('option').allTextContents(), [...railExamples, vtt]);
  await definition.selectOption({ label: train });
  await dialog.getByRole('button', { name: 'Add 添加' }).click();
  await dialog.waitFor({ state: 'detached' });
  await checkTrain('train/');
});
