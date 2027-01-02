import assert from 'node:assert/strict';
import { mkdir, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';

import type { Request } from '../../src/assistant/assistant_protocol.ts';
import { modelingBrowser } from './modeling_browser.ts';

test('the same assistant reads a quantity, operates a modal and reads the failed row in history', async t => {
  const { page, origin, directory } = await modelingBrowser(t);
  const time = '2027-01-01T10:00:00.000Z';
  const run = join(directory, 'Budget.' + time.replaceAll(':', '-') + '.orvd_result');
  await mkdir(run);
  await writeFile(join(run, 'web_run.json'), JSON.stringify({ project_name: 'Budget', started_at: time, finished_at: time,
    status: 'failed', reason: 'step budget', failure_stage: 'advance', time_seconds: 0, end_time_seconds: 1 }));
  await writeFile(join(run, 'failure_result.json'), '{}');

  const requests: Request[] = [];
  await page.route('**/api/assistant', route => {
    if (route.request().method() === 'GET') return route.fulfill({ json: [{ provider: 'openai', model: 'test-model', effort: 'medium' }] });
    const request: Request = route.request().postDataJSON();
    requests.push(request);
    const action = (control: string, value = '') => ({
      op: value ? 'fill' : 'click', value,
      target: Number(request.input.page.match(new RegExp('^\\[(\\d+)\\] ' + control, 'm'))?.[1]),
    });
    const control = ['Save as', 'Cancel', 'Computation history'][requests.length - 1];
    const actions = control ? [action('button ' + control)] :
      requests.length === 5 ? [action('button Create 创建'), action('button Cancel 取消')] :
      requests.length === 6 ? [action('text Position .*Y axis', '0'), action('text Position .*Z axis', '-1'), action('button Create 创建')] : [];
    const call = actions.length ? { id: 'step-' + requests.length, actions } : undefined;
    const events = [{ type: 'start', conversation: 'fixture' }, { type: 'record', entry: request.input },
      { type: 'record', entry: { kind: 'answer', text: call ? '' : 'Finished', call } }];
    return route.fulfill({ body: events.map(e => JSON.stringify(e) + '\n').join('') });
  });
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  await page.getByRole('textbox', { name: /Mass 质量/ }).first().waitFor();
  await page.getByRole('button', { name: /AI assistant/ }).click();
  const chat = page.getByRole('region', { name: /AI assistant/ });
  await chat.getByRole('option', { name: 'test-model · medium' }).waitFor({ state: 'attached' });
  await chat.getByRole('textbox').fill('Read the history');
  await chat.getByRole('button', { name: /Send 发送/ }).click();
  await chat.getByText('Finished').waitFor();
  assert.match(requests[0]!.input.page, /mass_kilograms[\s\S]*Mass 质量 "1"/);
  assert.match(requests[1]!.input.page, /Dialog · Save as[\s\S]*Project name/);
  assert.doesNotMatch(requests[1]!.input.page, /mass_kilograms|AI assistant/);
  assert.match(requests[3]!.input.page, /Budget[\s\S]*Failed[\s\S]*Failure details/);
  assert.equal(await page.getByRole('button', { name: /Failure details/ }).count(), 1);
  assert.ok(requests.slice(1).every(r => r.conversation === 'fixture' && r.input.kind === 'result' && r.input.steps[0]?.status === 'done'));

  await page.getByRole('button', { name: /Back to modelling/ }).click();
  await page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('arm_top.end');
  await form.getByRole('textbox', { name: /Position .*X axis/ }).fill('2');
  await chat.getByRole('textbox').fill('Create and correct the missing coordinates');
  await chat.getByRole('button', { name: /Send 发送/ }).click();
  await chat.getByText('Finished').nth(1).waitFor();
  const [refused, repaired] = requests.slice(5).map(r => r.input);
  assert.ok(refused?.kind === 'result' && repaired?.kind === 'result');
  assert.deepEqual(refused.steps.map(s => s.status), ['failed', 'skipped']);
  assert.match(refused.steps[0]!.detail, /Y axis/);
  assert.deepEqual(repaired.steps.map(s => s.status), ['done', 'done', 'done']);
  assert.match(repaired.page, /button arm_top\.end\b/);
  assert.match(repaired.page, /^arm_top\.end$/m);
});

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
});
