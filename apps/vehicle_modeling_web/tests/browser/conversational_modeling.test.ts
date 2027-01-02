import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import { UI_MESSAGE_STREAM_HEADERS, type UIMessageChunk } from 'ai';
import type { Page } from 'playwright-core';
import type { BoxGeometry, Mesh } from 'three';

import { modelingBrowser, observeRenderedScene, type RenderedCanvas } from './modeling_browser.ts';
import { openThreeCarProject } from './three_car_fixture.ts';

// Only the model is scripted. Selection, the service, the undo history and the canvas are live.
type Call = { toolName: string; input: unknown };
async function chatWith(page: Page, reply: (id: string, turn: number) => Call, followUp?: (result: unknown) => Call | undefined,
  pageOnly = false) {
  let turn = 0;
  let calls = 0;
  await page.route(pageOnly ? '**/api/chat?agent=ui' : '**/api/chat', async (route) => {
    const request = route.request();
    if (request.method() === 'GET') {
      return route.fulfill({ json: { configured: true, provider: pageOnly ? 'anthropic' : 'openai', model: 'test' } });
    }
    const { context, messages } = request.postDataJSON();
    const chunks: UIMessageChunk[] = [{ type: 'start' }, { type: 'start-step' }];
    const last = messages.at(-1);
    const tool = last.role === 'user' ? reply(pageOnly ? context.page : context.selection.id, ++turn) : followUp?.(last.parts.at(-1).output);
    if (tool) {
      chunks.push({ type: 'tool-input-available', toolCallId: 'call-' + ++calls, ...tool });
    } else {
      chunks.push({ type: 'text-start', id: 'response' },
        { type: 'text-delta', id: 'response', delta: '已收到工具结果 ' + turn }, { type: 'text-end', id: 'response' });
    }
    chunks.push({ type: 'finish-step' }, { type: 'finish' });
    await route.fulfill({ headers: UI_MESSAGE_STREAM_HEADERS,
      body: chunks.map((chunk) => 'data: ' + JSON.stringify(chunk) + '\n\n').join('') + 'data: [DONE]\n\n' });
  });
  const button = (name: string) => page.getByRole('button', { name, exact: true });
  return { chat: button('Chat 对话'), properties: button('Properties 属性'), apply: button('Apply 应用').and(page.locator(':enabled')),
    input: page.locator('textarea'), send: button('Send 发送') };
}

test('starter prompts follow the visible page without sending, editing or exposing chat controls', async t => {
  const { page, origin } = await modelingBrowser(t);
  page.setDefaultTimeout(5000);
  const views: string[] = [];
  await chatWith(page, view => {
    views.push(view);
    return { toolName: 'observe', input: { image: false } };
  }, undefined, true);
  await page.goto(origin + '/?agent=ui');
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  const draft = chat.getByRole('textbox');
  const choose = (name: RegExp) => chat.getByRole('button', { name }).click();
  await page.getByRole('button', { name: '打开 AI 建模助手' }).click();
  await choose(/搭一个单摆/);
  assert.match(await draft.inputValue(), /仿真 5 秒/);
  await choose(/轨道车辆示例/);
  assert.doesNotMatch(await draft.inputValue(), /仿真 5 秒/);
  await draft.fill('我自己的要求');
  await page.getByRole('button', { name: 'Results 结果' }).click();
  await page.getByRole('combobox', { name: 'Run 运行记录' }).waitFor();
  await chat.getByText('还没有运行记录').waitFor();
  assert.equal(await chat.getByText(/仿真 5 秒并回放/).count(), 0);
  assert.equal(await draft.inputValue(), '我自己的要求');
  assert.equal(views.length, 0);
  await draft.fill('怎样查看仿真结果？');
  await choose(/^发送$/);
  await chat.getByText('已收到工具结果 1').waitFor();
  assert.match(views[0]!, /Run 运行记录/);
  assert.doesNotMatch(views[0]!, /Single rigid body|AI 建模助手|我自己的要求/);
  await page.getByRole('button', { name: /Back to modelling/ }).click();
  await choose(/看示例/);
  await choose(/搭一个单摆/);
  await page.getByRole('button', { name: /Single rigid body/ }).click();
  await page.getByRole('navigation', { name: 'Model tree' }).waitFor();
  await choose(/看示例/);
  await choose(/介绍当前模型/);
  assert.match(await draft.inputValue(), /只解释/);
  assert.equal(views.length, 1);
});

test('Save as on tool 30 lets the user continue in chat without typing in the project name', async t => {
  const { page, origin, directory } = await modelingBrowser(t);
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  const dialog = page.getByRole('dialog', { name: 'Save as' });
  const views: string[] = [];
  const step = (view: string): Call | undefined => {
    views.push(view);
    const id = (pattern: RegExp) => Number(view.match(pattern)?.[1]);
    if (views.length < 30) return { toolName: 'observe', input: { image: false } };
    if (views.length === 30) return { toolName: 'operate', input: { actions: [
      { op: 'click', id: id(/\[(\d+)\] Save as /) },
    ] } };
    if (views.length === 31) return { toolName: 'operate', input: { actions: [
      { op: 'fill', id: id(/\[(\d+)\] Project name/), value: 'after_limit' },
      { op: 'click', id: id(/\[(\d+)\] Save保存/) },
    ] } };
  };
  await chatWith(page, view => step(view)!, r => step((r as { page: string }).page), true);
  await page.setViewportSize({ width: 1024, height: 720 });
  await page.goto(origin + '/?agent=ui&starting_point=single_body');
  await page.getByRole('button', { name: 'Save as 另存为' }).waitFor();
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  await chat.locator('textarea').fill('到第 30 步再另存');
  await chat.getByRole('button', { name: '发送' }).click();
  await dialog.waitFor({ timeout: 10000 });
  await page.locator('.page-chat [role=alert]').filter({ hasText: '30 步' }).waitFor({ timeout: 3000 });
  const input = page.locator('.page-chat textarea');
  const box = (await dialog.boundingBox())!;
  assert.ok(box.x + box.width < (await chat.boundingBox())!.x);
  assert.ok(await input.evaluate(el => el === document.activeElement), 'Save as blocked chat focus');
  await input.fill('暂存的草稿');
  await input.press('Escape');
  assert.equal(await dialog.getByRole('textbox').inputValue(), '');
  assert.equal(views.length, 30);
  await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
  const resume = chat.getByRole('button', { name: '继续', exact: true });
  assert.ok(await resume.evaluate(el => el === document.activeElement));
  await resume.click();
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  await chat.getByText('已收到工具结果 2').waitFor({ timeout: 5000 });
  const actions = chat.locator('details').filter({ hasText: '已执行 2 项操作' });
  assert.equal(await actions.locator('div').first().isVisible(), false);
  await actions.locator('summary').click();
  assert.match(await actions.innerText(), /after_limit/);
  assert.match(views[30]!, /Project name 工程名称 input=""/);
  assert.doesNotMatch(views[30]!, /New \/ Open|Undo/);
  assert.doesNotMatch(views.join('\n'), /AI 建模助手|暂存的草稿|到第 30 步再另存|建模要求/);
  assert.equal(await input.inputValue(), '暂存的草稿');
  assert.equal(await dialog.count(), 0);
  assert.ok(JSON.parse(await readFile(join(directory, 'after_limit.vehicle_project.json'), 'utf8')).model);
  await page.goto(origin + '/');
  await page.getByRole('button', { name: 'Save as 另存为' }).click();
  await dialog.waitFor();
  assert.ok(await dialog.evaluate(el => el.matches(':modal')), 'ordinary editing keeps native modal dialogs');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'detached' });
});

test('the assistant stays independent while moving, resizing and handling workspace dialogs', async t => {
  const { page, origin } = await modelingBrowser(t);
  page.setDefaultTimeout(6000);
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  const draft = chat.getByRole('textbox');
  const views: string[] = [];
  await chatWith(page, view => {
    views.push(view);
    return { toolName: 'observe', input: { image: false } };
  }, undefined, true);
  await page.goto(origin + '/?agent=ui&starting_point=single_body&select=rigid_body%3Abody');
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.waitFor();
  const launch = chat.getByRole('button', { name: '展开 AI 建模助手' });
  await launch.waitFor();
  const compact = (await chat.boundingBox())!;
  const workspace = (await page.locator('.view-area').boundingBox())!;
  assert.ok(compact.y + compact.height <= workspace.y, 'the launcher stays above the 3D view');
  await launch.click();
  const docked = (await chat.boundingBox())!;
  const properties = (await page.locator('.properties-panel').boundingBox())!;
  assert.ok(properties.x + properties.width <= docked.x, 'the dock leaves property editors uncovered');
  await chat.getByRole('button', { name: /介绍当前模型/ }).click();
  assert.match(await draft.inputValue(), /介绍当前模型/);
  assert.equal(views.length, 0);
  const move = async (selector: string, dx: number, dy: number) => {
    const rect = await chat.locator(selector).boundingBox();
    assert.ok(rect);
    await page.mouse.move(rect.x + 9, rect.y + 9);
    await page.mouse.down();
    await page.mouse.move(rect.x + 9 + dx, rect.y + 9 + dy, { steps: 4 });
    await page.mouse.up();
  };
  await move('.chat-handle', -210, 90);
  await chat.getByRole('button', { name: '停靠' }).waitFor();
  assert.ok((await chat.boundingBox())!.x < docked.x);
  await chat.getByRole('button', { name: '停靠' }).click();
  assert.deepEqual(await chat.boundingBox(), docked);
  await chat.getByRole('button', { name: '悬浮' }).click();
  assert.match(await draft.inputValue(), /介绍当前模型/);
  await chat.locator('.chat-handle').dblclick();
  const before = (await chat.boundingBox())!;
  await move('.chat-handle', -36, 15);
  await move('.chat-grip', -42, 8);
  const after = (await chat.boundingBox())!;
  assert.equal(after.x, before.x - 78);
  assert.equal(after.y, before.y + 15);
  assert.equal(after.width, before.width + 42);
  assert.equal(after.height, before.height + 8);
  await page.reload();
  await launch.click();
  await draft.waitFor();
  assert.deepEqual(await chat.boundingBox(), after);
  await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
  await page.locator('[data-row="subsystems"]').getByRole('button', { name: /Add instance/ }).click();
  const add = page.getByRole('dialog', { name: 'Add instance' });
  await add.waitFor();
  const saveButton = page.locator('.top-bar button[aria-keyshortcuts="Control+S"]');
  await saveButton.focus();
  assert.ok(await add.evaluate(el => el.contains(document.activeElement)), 'background must not receive focus');
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  await draft.fill('查看添加实例窗口');
  await draft.press('Enter');
  await chat.getByText('已收到工具结果 1').waitFor();
  assert.equal(await add.getByRole('textbox').first().inputValue(), '');
  assert.match(views[0]!, /Add 添加/);
  await add.getByRole('textbox').first().press('Escape');
  await add.waitFor({ state: 'detached' });
  await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
  await page.locator('[data-element="rigid_body:body"] .row-label').click();
  await mass.fill('1.5');
  await mass.press('Enter');
  await page.getByRole('status', { name: /Unsaved changes/ }).waitFor();
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: /Single rigid body/ }).click();
  const discard = page.getByRole('dialog', { name: 'Unsaved changes' });
  await discard.waitFor();
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  await draft.fill('查看未保存提示');
  await draft.press('Enter');
  await chat.getByText('已收到工具结果 2').waitFor();
  assert.match(views[1]!, /Keep editing/);
  assert.doesNotMatch(views.join('\n'), /Single rigid body|AI 建模助手|查看未保存提示|Save as 另存为/);
  const question = (await discard.boundingBox())!;
  assert.ok(question.x + question.width <= (await chat.boundingBox())!.x);
  await discard.getByRole('button', { name: /Keep editing/ }).click();
  assert.deepEqual(await chat.boundingBox(), after);
  assert.equal(await mass.inputValue(), '1.5');
  await draft.fill('保留到回放页');
  await draft.press('Control+s');
  await draft.press('Meta+s');
  assert.equal(await page.getByRole('dialog').count(), 0);
  await page.getByRole('button', { name: 'Results 结果' }).click();
  await page.getByRole('button', { name: /Back to modelling/ }).waitFor();
  assert.equal(await draft.inputValue(), '保留到回放页');
  const viewport = page.viewportSize()!;
  await page.setViewportSize({ width: 680, height: 420 });
  // The browser fires resize after the viewport command returns. Wait for the layout change.
  await page.waitForFunction(height => document.querySelector('.page-chat')!.getBoundingClientRect().height !== height, after.height);
  const fitted = (await chat.boundingBox())!;
  assert.ok(fitted.x >= 0 && fitted.y >= 0 && fitted.x + fitted.width <= 680 && fitted.y + fitted.height <= 420);
  await page.setViewportSize(viewport);
  await page.waitForFunction(height => document.querySelector('.page-chat')!.getBoundingClientRect().height === height, after.height);
  assert.deepEqual(await chat.boundingBox(), after);
});

test('stop and manual takeover interrupt pending actions even with Save as open', async t => {
  const { page, origin } = await modelingBrowser(t);
  page.setDefaultTimeout(5000);
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  const dialog = page.getByRole('dialog', { name: 'Save as' });
  let next = 0;
  await chatWith(page, view => {
    const id = Number(view.match(/\[(\d+)\] Project name/)?.[1]);
    return { toolName: 'operate', input: { actions: [{ op: 'wait' }, { op: 'fill', id, value: 'unexpected' }] } };
  }, () => { next++; return undefined; }, true);
  await page.goto(origin + '/?agent=ui&starting_point=single_body');
  await page.getByRole('button', { name: 'Save as 另存为' }).click();
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  const name = dialog.getByRole('textbox');
  for (const manual of [false, true]) {
    await chat.locator('textarea').fill('等待后输入');
    await chat.getByRole('button', { name: '发送' }).click();
    await chat.getByRole('button', { name: '停止' }).waitFor();
    if (manual) {
      await name.click();
      await name.fill('user_project');
    } else {
      await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
      await chat.getByRole('button', { name: '停止' }).click();
      await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
    }
    await chat.getByRole('alert').filter({ hasText: '已停止' }).waitFor();
    // Wait past the pending 800 ms operation to catch late writes after cancellation.
    await page.waitForTimeout(900);
    assert.equal(await name.inputValue(), manual ? 'user_project' : '');
    assert.equal(next, 0);
  }
  await name.press('Escape');
  await dialog.waitFor({ state: 'detached' });
});

test('a truncated step after a tool is visible and waits for the user to continue', async t => {
  const { page, origin } = await modelingBrowser(t);
  await page.clock.install();
  let calls = 0;
  let finishRequest!: () => void;
  const pending = new Promise<void>(resolve => { finishRequest = resolve; });
  await page.route('**/api/chat?agent=ui', async route => {
    if (route.request().method() === 'GET') {
      return route.fulfill({ json: { configured: true, provider: 'anthropic', model: 'test' } });
    }
    const chunks: UIMessageChunk[] = [{ type: 'start' }, { type: 'start-step' }];
    if (++calls === 1) {
      await pending;
      chunks.push({ type: 'tool-input-available', toolCallId: 'one', toolName: 'observe', input: { image: false } });
    } else if (calls === 3) {
      chunks.push({ type: 'text-start', id: 'ok' },
        { type: 'text-delta', id: 'ok', delta: '**已恢复**\n\n| 项目 | 值 |\n|---|---|\n| 文件 | `demo` |' },
        { type: 'text-end', id: 'ok' });
    }
    chunks.push({ type: 'finish-step' }, { type: 'finish', finishReason: calls === 2 ? 'length' : calls === 1 ? 'tool-calls' : 'stop' });
    await route.fulfill({ headers: UI_MESSAGE_STREAM_HEADERS,
      body: chunks.map(chunk => 'data: ' + JSON.stringify(chunk) + '\n\n').join('') + 'data: [DONE]\n\n' });
  });
  await page.goto(origin + '/?agent=ui');
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  const send = async (value: string) => {
    await chat.locator('textarea').fill(value);
    await chat.getByRole('button', { name: '发送' }).click();
  };
  await send('查看当前网页');
  await chat.getByRole('button', { name: '停止' }).waitFor();
  await page.clock.fastForward(8000);
  await chat.getByText(/等待模型/).waitFor({ timeout: 3000 });
  await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
  assert.match(await chat.getByRole('status').innerText(), /等待模型/);
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  assert.match(await chat.getByRole('status').innerText(), /等待模型/);
  finishRequest();
  await chat.getByRole('alert').filter({ hasText: '输出上限' }).waitFor({ timeout: 5000 });
  assert.equal(calls, 2);
  await chat.getByRole('button', { name: '收起 AI 建模助手' }).click();
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  assert.ok(await chat.locator('textarea').evaluate(el => el === document.activeElement));
  await send('请继续');
  await chat.getByText('已恢复').waitFor({ timeout: 5000 });
  assert.equal(await chat.getByRole('cell', { name: 'demo' }).innerText(), 'demo');
  assert.equal(await chat.getByRole('alert').count(), 0);
  await send('再检查');
  await chat.getByRole('alert').filter({ hasText: '未返回文字' }).waitFor({ timeout: 5000 });
  assert.equal(calls, 4);
});

test('page-only chat edits a visible field, sees the viewport and cannot target its own panel', async t => {
  const { page, origin } = await modelingBrowser(t);
  const views: string[] = [];
  let image = '';
  let failure = '';
  await chatWith(page, view => {
    views.push(view);
    const id = Number(view.match(/\[(\d+)\] Mass 质量 input="1"/)?.[1] ?? 0);
    return { toolName: 'operate', input: { actions: [{ op: 'fill', id, value: '1.2' }] } };
  }, result => {
    const receipt = result as { page: string; jpeg?: string; error?: string };
    views.push(receipt.page);
    if (views.length === 2) return { toolName: 'observe', input: { image: true } };
    if (views.length === 3) {
      image = receipt.jpeg ?? '';
      return { toolName: 'operate', input: { actions: [{ op: 'click', id: 999999 }] } };
    }
    failure = receipt.error ?? '';
  }, true);
  await page.goto(origin + '/?agent=ui&starting_point=single_body&select=rigid_body%3Abody');
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.waitFor();
  const chat = page.getByRole('complementary', { name: 'AI 建模助手' });
  await chat.getByRole('button', { name: '展开 AI 建模助手' }).click();
  await chat.locator('textarea').fill('仅在对话中可见的要求');
  await chat.getByRole('button', { name: '发送' }).click();
  await chat.getByText('已收到工具结果 1').waitFor();
  assert.equal(await mass.inputValue(), '1.2');
  assert.match(views[1]!, /Mass 质量 input="1\.2"/);
  assert.doesNotMatch(views.join('\n'), /仅在对话中可见的要求|AI 建模助手|停止|清空|Chat 对话/);
  assert.match(image, /^\/9j\//);
  assert.match(failure, /已失效/);
});

test('two approvals attach the cube, run the checked project, and open the measured joint angle with playback', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  const chat = page.locator('.modeling-chat');
  const ui = await chatWith(page, id => ({ toolName: 'attach_world_hinge', input: { id, pivot_m: [0.5, 0, -0.5], axis: 'Y' } }), reply => {
    const result = reply as { jointId?: string; simulation?: unknown };
    if (result.jointId && !result.simulation) return { toolName: 'simulate_joint', input: { id: result.jointId, duration_s: 10, interval_s: 0.01 } };
  });
  await page.goto(origin + '/?starting_point=single_body&select=rigid_body%3Abody');
  await ui.chat.click();
  await ui.input.fill('将立方体悬挂在上棱，仿真十秒并分析周期');
  await ui.send.click();
  const approve = async (button: ReturnType<Page['locator']>) => {
    await button.or(chat.locator('.chat-error').first()).first().waitFor({timeout: 10000});
    assert.ok(await button.isVisible(), await chat.innerText());
    await button.click();
  };
  await approve(ui.apply);
  await approve(chat.getByRole('button', { name: 'Run 运行' }));
  await chat.getByText('已收到工具结果 1').waitFor();
  assert.match(await chat.innerText(), /4 个周期 · 平均 2\.025\d+ s/);
  await chat.getByText('查看关节角与回放').click();
  await page.locator('.recorded-scene-viewport canvas').waitFor();
  await page.getByRole('img', { name: /Joint angle/i }).locator('polyline').first().waitFor({timeout: 5000});
});

test('cancelling the run leaves the confirmed hinge alone, and a stale run cannot start', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  const chat = page.locator('.modeling-chat');
  const simulate = { toolName: 'simulate_joint', input: { id: 'revolute_joint:body_hinge', duration_s: 10, interval_s: 0.01 } };
  const ui = await chatWith(page, (id, turn) => turn === 1
    ? { toolName: 'attach_world_hinge', input: { id, pivot_m: [0.5, 0, -0.5], axis: 'Y' } }
    : simulate, reply => (reply as { jointId?: string }).jointId ? simulate : undefined);
  const applied: string[] = [];
  page.on('request', request => {
    if (request.url() !== origin + '/api/command') return;
    const { command, review } = request.postDataJSON();
    if (review === false || command === 'start_job') applied.push(command);
  });
  await page.goto(origin + '/?starting_point=single_body&select=rigid_body%3Abody');
  await ui.chat.click();
  await ui.input.fill('建立物理单摆并仿真');
  await ui.send.click();
  await ui.apply.click();
  await chat.getByRole('button', { name: 'Cancel 取消' }).click();
  await chat.getByText('已收到工具结果 1').waitFor();
  await ui.input.fill('再考虑运行');
  await ui.send.click();
  const run = chat.getByRole('button', { name: 'Run 运行' });
  await run.waitFor();
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await chat.getByText(/已失效/).waitFor();
  assert.equal(await run.count(), 0);
  assert.deepEqual(applied, ['attach_world_hinge']);
});

test('chat follows the picked instance, preserves the draft, and rejects an edit superseded by hand', async (t) => {
  const browser = await modelingBrowser(t);
  const { page } = browser;
  const ui = await chatWith(page, (id) => ({ toolName: 'edit_property', input: { id, property: 'mass_kilograms', value: 9000 } }));
  await openThreeCarProject(browser);
  await page.getByRole('searchbox').fill('front_bogie_frame');
  const body = (car: number) => page.locator(`[data-element="rigid_body:car_${car}/front_bogie_frame"] .row-label`);
  await body(1).click();
  await ui.chat.click();
  const prompt = '把当前构架的质量改为 9000 kg';
  await ui.input.fill(prompt);
  await ui.properties.click();
  await ui.chat.click();
  await body(2).click();
  await page.locator('[data-element="rigid_body:car_2/front_bogie_frame"] [aria-current="true"]').waitFor();
  assert.equal(await ui.input.inputValue(), prompt);
  const unsaved = page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true });
  await ui.send.click();
  await ui.apply.waitFor();
  assert.equal(await unsaved.count(), 0);
  await ui.apply.click();
  await unsaved.waitFor();
  await page.getByText('已收到工具结果 1').waitFor();
  await ui.input.focus();
  await ui.input.press('Control+z');
  await ui.properties.click();
  const mass = page.locator('[data-property="mass_kilograms"] input');
  for (const [car, expected] of [[1, '8900'], [3, '8900'], [2, '9000']] as const) {
    await body(car).click();
    await page.locator('.selection-name').filter({ hasText: 'car_' + car + '/' }).waitFor();
    assert.equal(await mass.inputValue(), expected);
  }
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await unsaved.waitFor({ state: 'hidden' });
  assert.equal(await mass.inputValue(), '8900');
  await ui.chat.click();
  await ui.input.fill(prompt);
  await ui.send.click();
  await ui.apply.waitFor();
  await ui.properties.click();
  await mass.fill('8950');
  await ui.chat.click(); // Leaving the field commits the manual edit.
  await page.getByText(/已失效/).first().waitFor();
  assert.equal(await ui.apply.count(), 0);
  await ui.properties.click();
  assert.equal(await mass.inputValue(), '8950');
});

test('view and vector tools move the visible centre of mass and the normal undo restores it', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  const contexts: { revision: number; selection: { properties: { name: string; value: unknown }[] } }[] = [];
  page.on('request', request => {
    if (request.url() === origin + '/api/chat' && request.method() === 'POST') contexts.push(request.postDataJSON().context);
  });
  const ui = await chatWith(page, (id, turn) => turn === 1
    ? { toolName: 'set_view', input: { preset: 'side', frames: true, centerOfMass: true } }
    : turn === 2 ? { toolName: 'edit_property', input: { id, property: 'center_of_mass_in_body_frame_meters', value: [0.2, 0, 0] } }
    : { toolName: 'inspect_object', input: { id } });
  await page.goto(origin + '/?starting_point=single_body');
  await page.locator('[data-row="rigid_body:body"] .row-label').click();
  await ui.chat.click();
  const expectMarker = (x: number) => page.waitForFunction((x) => {
    const view = document.querySelector<RenderedCanvas>('.viewport canvas')?.view;
    if (!view || Math.abs(view.camera.position.x) > 1e-6) return false;
    const positions: number[] = [];
    view.scene.traverseVisible((object) => {
      if (object.name === 'center-of-mass') positions.push(object.getWorldPosition(object.position.clone()).x);
    });
    return positions.length === 1 && Math.abs(positions[0]! - x) < 1e-6;
  }, x);
  await ui.input.fill('切换侧视图，显示坐标系与质心');
  await ui.send.click();
  await page.getByText('已收到工具结果 1').waitFor();
  await page.getByRole('button', { name: /Frames 坐标系/, pressed: true }).waitFor();
  await expectMarker(0);
  await ui.input.fill('质心沿刚体 X 方向移动 200 mm');
  await ui.send.click();
  await ui.apply.click();
  await expectMarker(0.2);
  await page.getByText('已收到工具结果 2').waitFor();
  await ui.input.fill('现在质心在哪里？');
  await ui.send.click();
  await page.getByText('已收到工具结果 3').waitFor();
  // Both requests of the edit turn carry the original vector. Only the next user message sees its new value.
  assert.deepEqual(contexts.map(c => c.revision), [0, 0, 0, 0, 1, 1]);
  assert.deepEqual(contexts[3], contexts[2]);
  assert.deepEqual(contexts[3]!.selection.properties.find(p => p.name === 'center_of_mass_in_body_frame_meters')?.value, [0, 0, 0]);
  assert.deepEqual(contexts[4]!.selection.properties.find(p => p.name === 'center_of_mass_in_body_frame_meters')?.value, [0.2, 0, 0]);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await expectMarker(0);
});

test('one chat turn follows the body’s geometry group to the cube before resizing the rendered box', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await observeRenderedScene(page);
  const size = [2, 0.5, 0.2];
  const ui = await chatWith(page, () => ({ toolName: 'find_objects', input: { query: 'rigid_body:body' } }), result => {
    const { objects, id, children, properties, selected } = result as {
      objects?: { id: string }[]; id?: string; properties?: { name: string; value: unknown }[]; selected?: { id: string };
      children?: { id: string; name: string }[];
    };
    if (objects) return { toolName: 'inspect_object', input: { id: objects[0]!.id } };
    if (id === 'rigid_body:body') return { toolName: 'inspect_object', input: { id: children!.find(c => c.name === '几何')!.id } };
    if (id === 'geometry:rigid_body:body') return { toolName: 'inspect_object', input: { id: children![0]!.id } };
    if (properties) {
      assert.deepEqual(properties.find(field => field.name === 'size_meters')?.value, [1, 1, 1]);
      return { toolName: 'show_object', input: { id } };
    }
    if (selected) return { toolName: 'edit_property', input: { id: selected.id, property: 'size_meters', value: size } };
  });
  await page.goto(origin + '/?starting_point=single_body');
  await page.locator('[data-row="rigid_body:body"] .row-label').click();
  await ui.chat.click();
  await ui.input.fill('把立方体的外形改为 2 × 0.5 × 0.2 m');
  await ui.send.click();
  await page.locator('[data-element="visual_box:body_cube"] [aria-current="true"]').waitFor();
  await ui.apply.click();
  await page.getByText('已收到工具结果 1').waitFor();
  await page.waitForFunction(([width, height, depth]) => {
    const scene = document.querySelector<RenderedCanvas>('.viewport canvas')!.view.scene;
    let found = false;
    scene.traverseVisible(object => {
      const geometry = (object as Mesh<BoxGeometry>).geometry;
      if (geometry?.type !== 'BoxGeometry') return;
      const p = geometry.parameters;
      found ||= p.width === width && p.height === height && p.depth === depth;
    });
    return found;
  }, size);
});
