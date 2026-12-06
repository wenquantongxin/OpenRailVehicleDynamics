import assert from 'node:assert/strict';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

test('camera and display tools fit side by side with the properties panel open at 1000 pixels', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1000, height: 810 });
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  await page.locator('.properties-panel [data-property="mass_kilograms"] input').waitFor();
  const views = page.getByRole('group', { name: 'View 视角', exact: true });
  const display = page.getByRole('group', { name: 'Display 显示', exact: true });
  await views.getByRole('button', { name: 'Front 正面' }).waitFor();
  const left = (await views.boundingBox())!;
  const right = (await display.boundingBox())!;
  const canvas = (await page.locator('.viewport canvas').boundingBox())!;
  assert.equal(left.y, right.y);
  assert.ok(left.x >= canvas.x && right.x + right.width <= canvas.x + canvas.width);
  const gap = right.x - (left.x + left.width);
  assert.ok(gap > 0, `camera and display tools overlap by ${-gap}px`);
  t.diagnostic(`Canvas ${canvas.width}px, tool groups ${left.width}px and ${right.width}px, gap ${gap}px.`);

  const plan = views.getByRole('button', { name: 'Plan 俯视', exact: true });
  await plan.hover();
  await page.getByRole('tooltip').filter({ hasText: 'Plan 俯视' }).waitFor();
  await views.getByRole('button', { name: 'Front 正面' }).click();
  const modes = display.getByRole('radiogroup', { name: 'Body parts' });
  await modes.getByRole('radio', { name: 'Solid 实体', checked: true }).waitFor();
  await modes.getByRole('radio', { name: 'X-ray 透视' }).click();
  await modes.getByRole('radio', { name: 'X-ray 透视', checked: true }).waitFor();
  await display.getByRole('button', { name: 'Frames 坐标系', pressed: false }).click();
  await display.getByRole('button', { name: 'Frames 坐标系', pressed: true }).waitFor();
});

test('toolbar hints show bilingual names and shortcuts on hover and keyboard focus, including disabled commands', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.setViewportSize({ width: 1000, height: 810 });
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  const bar = page.getByRole('banner');
  const undo = bar.getByRole('button', { name: 'Undo 撤销', exact: true });
  const redo = bar.getByRole('button', { name: 'Redo 重做', exact: true, disabled: true });
  const tip = page.getByRole('tooltip');
  const hint = (text: string) => tip.filter({ hasText: text }).waitFor();
  await bar.getByRole('button', { name: 'Save 保存', exact: true }).hover();
  await hint('Save 保存 Ctrl+S');
  await redo.hover();
  await hint('Redo 重做 Ctrl+Shift+Z · Ctrl+Y');
  await page.mouse.move(1, 1);
  await tip.waitFor({ state: 'hidden' });
  await undo.focus();
  await page.keyboard.press('Tab');
  assert.ok(await redo.evaluate((button) => document.activeElement === button));
  await hint('Redo 重做 Ctrl+Shift+Z · Ctrl+Y');
  const sent: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) sent.push(request.postDataJSON().command);
  });
  await page.keyboard.press('Enter');
  await page.keyboard.press('Space');
  assert.ok(!sent.includes('redo'));
  await page.keyboard.press('Escape');
  await tip.waitFor({ state: 'hidden' });

  await bar.getByRole('button', { name: 'Check passed 检查通过', exact: true }).hover();
  await hint('Check passed 检查通过');
  const box = (await tip.boundingBox())!;
  assert.ok(box.x >= 0 && box.x + box.width <= 1000 && box.y >= 0 && box.y + box.height <= 810);
  await bar.locator('.edited-name').hover();
  await hint('New project 新工程 · single_body');
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.fill(String(Number(await mass.inputValue()) + 1));
  await mass.press('Enter');
  await bar.getByRole('status', { name: 'Unsaved changes 未保存的更改' }).hover();
  await hint('Unsaved changes 未保存的更改');
});
