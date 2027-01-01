import assert from 'node:assert/strict';
import { copyFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { test } from 'node:test';
import type { Page, Request } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import { modelingBrowser } from './modeling_browser.ts';
import { openThreeCarProject, readJson } from './three_car_fixture.ts';

const originTitle = 'World origin 世界原点';

async function createWorldMarker(page: Page, name: string, owner = '') {
  const group = owner ? `world_markers:${owner}` : 'world_markers';
  await page.locator(`[data-row="${group}"]`).getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  assert.equal(await form.locator('[data-property="body_name"] .value').innerText(), originTitle);
  await form.locator('[data-property="name"] input').fill(name);
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText(owner ? `${owner}/${name}` : name, { exact: true }).waitFor();
}

test('a cube and a newly created body can choose the world origin or a named world marker', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  const search = page.getByRole('searchbox');
  const originRow = page.getByRole('button', { name: originTitle, exact: true });
  for (const query of ['world', '世界原点']) {
    await search.fill(query);
    await originRow.waitFor();
  }
  await originRow.click();
  const panel = page.locator('.properties-panel');
  await panel.getByText('只读', { exact: true }).waitFor();
  assert.ok((await panel.locator('.selection-head').innerText()).includes(originTitle));
  assert.equal(await panel.locator('.property-list, .remove-button').count(), 0);
  await search.fill('');
  await createWorldMarker(page, 'ceiling');

  await page.locator('[data-row="rigid_body:body"] .row-label').click();
  await panel.getByRole('button', { name: /Change…/ }).click();
  const change = panel.locator('.attachment-change');
  await change.getByRole('radio', { name: /Weld joint/ }).click();
  await change.locator('[data-property="name"] input').fill('hold_cube');
  const child = change.locator('[data-property="child_frame_name"]');
  await child.getByRole('combobox').click();
  assert.deepEqual(await child.locator('.choice-name').allTextContents(), ['body']);
  await child.getByRole('combobox').press('Escape');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').click();
  assert.deepEqual(await parent.locator('.choice-name').allTextContents(), [originTitle, 'ceiling']);
  await parent.getByRole('combobox').fill('世界原点');
  await parent.getByRole('combobox').press('Enter');
  assert.equal(await parent.getByRole('combobox').inputValue(), originTitle);
  await change.getByRole('button', { name: 'Apply 应用' }).click();
  await panel.getByRole('button', { name: /World origin 世界原点/ }).click();
  await panel.getByText('只读', { exact: true }).waitFor();

  await page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' }).click();
  const create = panel.locator('.creation-form');
  await create.locator('[data-property="name"] input').fill('second');
  await create.getByRole('radio', { name: /Weld joint/ }).click();
  await create.locator('.joint-fields [data-property="name"] input').fill('hold_second');
  const newParent = create.locator('[data-property="parent_frame_name"]');
  await newParent.getByRole('combobox').click();
  assert.deepEqual(await newParent.locator('.choice-name').allTextContents(), [originTitle, 'ceiling', 'body']);
  await newParent.getByRole('option').filter({ hasText: 'ceiling' }).click();
  await create.getByRole('button', { name: 'Create 创建' }).click();
  await panel.locator('.attachment-links').getByRole('button', { name: /ceiling/ }).waitFor();
});

test('a nested joint stores the global world name and follows a local marker through rename, removal and undo', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const cube = await readJson(join(bundledDataRoot, 'apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json'));
  cube.model.subsystems = [{ name: 'unit', model: structuredClone(cube.model) }];
  const file = join(directory, 'cubes.vehicle_project.json');
  await writeFile(file, JSON.stringify(cube));
  await page.goto(`${origin}/?project=cubes`);
  for (const key of ['subsystems', 'instance:unit'])
    await page.locator(`[data-row="${key}"]`).getByRole('button', { name: 'Open', exact: true }).click();
  await createWorldMarker(page, 'eye', 'unit');
  const panel = page.locator('.properties-panel');
  await page.locator('[data-row="joints:unit"]').getByRole('button', { name: 'Create' }).click();
  await panel.getByRole('button', { name: 'unit/body', exact: true }).click();
  const change = panel.locator('.attachment-change');
  await change.getByRole('radio', { name: /Weld joint/ }).click();
  await change.locator('[data-property="name"] input').fill('support');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').click();
  assert.deepEqual(await parent.locator('.choice-name').allTextContents(), [originTitle, 'eye']);
  await parent.getByRole('combobox').fill('world');
  await parent.getByRole('option', { name: originTitle }).click();
  await change.getByRole('button', { name: 'Apply 应用' }).click();
  await change.waitFor({ state: 'hidden' });

  const savedJoints = async () => {
    await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
    await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor({ state: 'hidden' });
    return (await readJson(file)).model.subsystems[0].model.vehicle_definition.weld_joints;
  };
  assert.equal((await savedJoints())[0].parent_frame_name, 'world');
  const search = page.getByRole('searchbox');
  const select = async (kind: string, name: string) => {
    await search.fill(name);
    await page.locator(`[data-element="${kind}:unit/${name}"] .row-label`).click();
    await panel.locator('.selection-name').getByText(`unit/${name}`, { exact: true }).waitFor();
    await search.fill('');
  };
  await select('weld_joint', 'support');
  const field = panel.locator('[data-property="parent_frame_name"]');
  await field.getByRole('combobox').fill('eye');
  await field.getByRole('option').filter({ hasText: 'eye' }).click();
  await field.locator('input[value="eye"]').waitFor();
  await select('fixed_frame', 'eye');
  const name = panel.locator('[data-property="name"] input');
  await name.fill('beam');
  await name.press('Enter');
  await page.locator('[data-element="fixed_frame:unit/beam"] [aria-current="true"]').waitFor();
  assert.equal((await savedJoints())[0].parent_frame_name, 'beam');
  await panel.getByRole('button', { name: 'Remove 删除' }).click();
  const dialog = page.getByRole('alertdialog');
  await dialog.waitFor();
  assert.deepEqual(await dialog.locator('.removed-name').allTextContents(), ['unit/beam', 'unit/support']);
  await dialog.getByRole('button', { name: /Remove all 2/ }).click();
  await dialog.waitFor({ state: 'hidden' });
  assert.deepEqual(await savedJoints(), []);
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await page.locator('[data-element="fixed_frame:unit/beam"] [aria-current="true"]').waitFor();
  assert.equal((await savedJoints())[0].parent_frame_name, 'beam');
});

test('picking or creating opens properties and only the panel button collapses them', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  await page.getByRole('button', { name: /Overview 全景/ }).waitFor();

  const panel = page.locator('.properties-panel');
  const expand = panel.getByRole('button', { name: 'Expand properties 展开属性' });
  const collapse = panel.getByRole('button', { name: 'Collapse properties 收起属性' });
  await expand.waitFor();
  const canvas = page.locator('.viewport canvas');
  const full = await canvas.boundingBox();
  assert.ok(full);
  const rail = (await expand.boundingBox())!;
  assert.ok(rail.width > 0 && rail.width < 40);
  assert.equal(full.x + full.width, (await panel.boundingBox())!.x);

  await canvas.click();
  await panel.locator('[data-property="mass_kilograms"] input').waitFor();
  assert.ok((await canvas.boundingBox())!.width < full.width);

  await canvas.click({ position: { x: 15, y: 80 } });
  await panel.locator('.panel-empty').waitFor();
  assert.ok(await collapse.isVisible());
  await collapse.click();
  await expand.waitFor();
  assert.equal((await canvas.boundingBox())!.width, full.width);

  const add = page.locator('[data-row="bodies"]').getByRole('button', { name: 'Create' });
  await add.click();
  const form = panel.locator('form.creation-form');
  const name = form.locator('[data-property="name"] input');
  await name.fill('first_draft');
  await add.click();
  await page.waitForFunction(() => document.querySelector<HTMLInputElement>('.creation-form [data-property="name"] input')?.value === '');
  await form.getByRole('button', { name: 'Cancel 取消' }).click();
  await panel.locator('.panel-empty').waitFor();
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  await page.getByRole('button', { name: /Empty rail project/ }).click();
  await page.locator('header .edited-name').filter({ hasText: 'empty_rail' }).waitFor();
  await expand.waitFor();
});

test('a spring stays in its car while picking, browsing and closing the properties panel', async (t) => {
  const browser = await modelingBrowser(t);
  const file = await openThreeCarProject(browser);
  const { page } = browser;
  await page.setViewportSize({ width: 1000, height: 810 });
  const row = (key: string) => page.locator(`[data-row="${key}"]`);
  for (const key of ['subsystems', 'instance:car_2'])
    await row(key).getByRole('button', { name: 'Open', exact: true }).click();
  await row('force_elements:car_2').getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Point-to-point linear spring/ }).click();
  const form = page.locator('form.creation-form');
  const name = form.locator('[data-property="name"] input');
  const spring = 'secondary_spring';
  const ends = { reference_frame_name: 'front_coupler_mount', opposite_frame_name: 'front_bogie_frame' };
  await name.fill(spring);
  for (const [property, frame] of Object.entries(ends)) {
    const field = form.locator(`[data-property="${property}"]`);
    await field.getByRole('combobox').fill(frame);
    await field.locator('.choice-name').filter({ hasText: new RegExp('^' + frame + '$') }).click();
  }

  const canvas = page.locator('.viewport canvas');
  await canvas.click({ position: { x: 20, y: 120 } });
  assert.equal(await name.inputValue(), spring);
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  const side = (await canvas.boundingBox())!;
  const firstCar = { x: side.width * 0.3, y: side.height / 2 - 8 };
  await canvas.hover({ position: firstCar });
  await page.locator('.hover-label:visible').filter({ hasText: 'Rigid body · car_1/carbody' }).waitFor();
  await canvas.click({ position: firstCar });
  await row('rigid_body:car_1/carbody').locator('[aria-current="true"]').waitFor();
  await row('instance:car_2').locator('.row-label').click();
  await row('instance:car_2').locator('[aria-current="true"]').waitFor();
  const globals = row('globals').locator('.row-toggle');
  await globals.click();
  assert.equal(await globals.getAttribute('aria-expanded'), 'true');
  await globals.click();
  await page.mouse.move(side.x + 35, side.y + 120);
  await page.mouse.down();
  await page.mouse.move(side.x + 90, side.y + 150, { steps: 5 });
  await page.mouse.up();
  assert.ok(await row('instance:car_2').locator('[aria-current="true"]').isVisible());
  await page.getByRole('button', { name: 'Collapse properties 收起属性' }).click();
  await form.waitFor({ state: 'hidden' });
  assert.equal(await form.count(), 1);
  await page.keyboard.press('Tab');
  assert.equal(await form.locator(':focus').count(), 0);
  await page.getByRole('button', { name: 'Expand properties 展开属性' }).click();
  assert.equal(await name.inputValue(), spring);
  for (const [property, frame] of Object.entries(ends))
    assert.equal(await form.locator(`[data-property="${property}"] input`).inputValue(), frame);

  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').filter({ hasText: 'car_2/' + spring }).waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: 'Unsaved changes 未保存的更改', exact: true }).waitFor({ state: 'hidden' });
  const stored = [];
  for (const car of (await readJson(file)).model.subsystems) {
    for (const force of car.model.vehicle_definition.force_elements) {
      if (force.name === spring)
        stored.push([car.name, force.reference_frame_name, force.opposite_frame_name]);
    }
  }
  assert.deepEqual(stored, [['car_2', ends.reference_frame_name, ends.opposite_frame_name]]);
});

test('attachment from the joints row or body properties keeps its body when selection changes', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body`);
  const row = (key: string) => page.locator(`[data-row="${key}"]`);
  await row('bodies').getByRole('button', { name: 'Create' }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('body');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await form.getByRole('alert').waitFor();
  assert.equal(await form.locator('[data-property="name"] input').inputValue(), 'body');
  await form.locator('[data-property="name"] input').fill('sensor');
  await form.getByRole('button', { name: 'Create 创建' }).click();
  const sensor = row('rigid_body:sensor');
  await sensor.locator('[aria-current="true"]').waitFor();
  const body = row('rigid_body:body');
  const change = page.locator('form.attachment-change');

  await page.getByRole('button', { name: 'Collapse properties 收起属性' }).click();
  await row('joints').getByRole('button', { name: 'Create' }).click();
  await page.locator('.properties-panel').getByRole('button', { name: 'sensor', exact: true }).click();
  await body.locator('.row-label').click();
  await body.locator('[aria-current="true"]').waitFor();
  assert.equal(await page.locator('.selection-name').innerText(), 'sensor');
  await change.getByRole('button', { name: 'Cancel 取消' }).click();
  await page.locator('.selection-name').filter({ hasText: /^body$/ }).waitFor();

  await sensor.locator('.row-label').click();
  await page.getByRole('button', { name: /Change…/ }).click();
  await change.getByRole('radio', { name: /Weld joint/ }).click();
  const name = change.locator('[data-property="name"] input');
  await name.fill('invalid/name');
  const parent = change.locator('[data-property="parent_frame_name"]');
  await parent.getByRole('combobox').fill('body');
  await parent.locator('.choice-name').filter({ hasText: /^body$/ }).click();
  await page.locator('.viewport canvas').click({ position: { x: 15, y: 80 } });
  await body.locator('.row-label').click();
  await body.locator('[aria-current="true"]').waitFor();
  assert.equal(await page.locator('.selection-name').innerText(), 'sensor');
  const apply = change.getByRole('button', { name: 'Apply 应用' });
  await apply.click();
  await change.getByRole('alert').waitFor();
  assert.equal(await name.inputValue(), 'invalid/name');
  assert.equal(await parent.getByRole('combobox').inputValue(), 'body');
  await name.fill('sensor_weld');
  await apply.click();
  await page.locator('.selection-name').filter({ hasText: /^body$/ }).waitFor();
  await sensor.locator('.row-label').click();
  await page.locator('.attachment-section').getByRole('button', { name: /sensor_weld/ }).waitFor();
});

test('unavailable tree rows disclose their notes without changing the selection', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.waitFor();
  const tree = page.getByRole('navigation', { name: 'Model tree' });
  await tree.locator('[data-row="globals"] .row-toggle').click();

  for (const [key, description] of [
    ['views', '三维视图的保存视角。'],
  ] as const) {
    const row = tree.locator(`[data-row="${key}"]`);
    const toggle = row.locator('.row-toggle');
    const note = tree.getByText(description, { exact: true });
    assert.ok(await row.getByText('尚未提供', { exact: true }).isVisible());
    assert.equal(await toggle.getAttribute('aria-expanded'), 'false');
    assert.equal(await note.isVisible(), false);
    await toggle.click();
    await note.waitFor();
    assert.equal(await toggle.getAttribute('aria-expanded'), 'true');
    assert.ok(await mass.isVisible());
    await toggle.press('Space');
    await note.waitFor({ state: 'hidden' });
    assert.equal(await toggle.getAttribute('aria-expanded'), 'false');
    assert.ok(await mass.isVisible());

    const title = row.locator('.row-title');
    await title.click();
    await note.waitFor();
    assert.ok(await mass.isVisible());
    await title.click();
    await note.waitFor({ state: 'hidden' });
    assert.ok(await mass.isVisible());
  }
});

test('a time table is one edit on creation or replacement and survives refusal, undo and save', async (t) => {
  const { page, origin, directory } = await modelingBrowser(t);
  const file = 'single_body.vehicle_project.json';
  await copyFile(new URL(`../../project_templates/${file}`, import.meta.url), join(directory, file));
  const commands: string[] = [];
  page.on('request', (request) => {
    if (request.url().endsWith('/api/command')) commands.push(request.postDataJSON().command);
  });
  await page.goto(`${origin}/?project=single_body`);
  await page.locator('[data-row="force_elements"]').getByRole('button', { name: 'Create' }).click();
  await page.getByRole('button', { name: /^Prescribed force/ }).click();
  const form = page.locator('form.creation-form');
  await form.locator('[data-property="name"] input').fill('load');
  for (const [end, name] of [['reference', 'world'], ['opposite', 'body']] as const) {
    const field = form.locator(`[data-property="${end}_frame_name"]`);
    await field.getByRole('combobox').fill(name);
    await field.getByRole('option').first().click();
  }
  const direction = form.locator('[data-property="direction_in_reference_frame"] input');
  for (const [i, text] of ['1', '0', '0'].entries()) await direction.nth(i).fill(text);

  const property = page.locator('[data-property="force_newtons"]');
  const edit = property.getByRole('button', { name: /Edit time curve/ });
  const dialog = page.getByRole('dialog', { name: 'Edit time curve' });
  const apply = dialog.getByRole('button', { name: /Apply/ });
  const mode = dialog.getByRole('combobox');
  const cells = dialog.locator('tbody input');
  await edit.click();
  await mode.selectOption('smooth_step5');
  await dialog.getByRole('button', { name: /Paste table/ }).click();
  const paste = dialog.locator('textarea');
  const replace = dialog.getByRole('button', { name: /Replace rows/ });
  await paste.fill('0\t1\n1\t');
  await replace.click();
  await dialog.getByText(/load.*force_newtons.*第 2 行第 2 列/).waitFor();
  await paste.fill('-1\t.5\n0.10000000025\t-2e1\n');
  await replace.click();
  await dialog.getByRole('button', { name: /Add row/ }).click();
  await cells.nth(4).fill('1');
  await cells.last().press('Enter');
  await apply.click();
  await dialog.locator('input[aria-invalid=true]:focus').waitFor();
  await dialog.getByRole('button', { name: 'Remove row 3' }).click();
  const preview = dialog.getByRole('button', { name: /Preview/ });
  const plot = dialog.getByRole('img', { name: /Force/ });
  await preview.click();
  await plot.locator('circle').nth(1).waitFor();
  assert.equal(commands.filter((c) => c === 'preview_time_value').length, 1);
  await page.keyboard.press('Control+s');
  await apply.click();
  await property.getByText(/2 rows/).waitFor();
  assert.ok(!commands.some((c) => ['add_element', 'set_property', 'save_vehicle_project'].includes(c)));
  await form.getByRole('button', { name: 'Create 创建' }).click();
  await page.locator('.selection-name').getByText('load', { exact: true }).waitFor();
  assert.equal(commands.filter((c) => c === 'add_element').length, 1);
  await edit.click();
  await plot.locator('circle').nth(1).waitFor();
  // Hold back the narrow window until the full table has arrived.
  let release!: () => void;
  const held = new Promise<void>((resolve) => { release = resolve; });
  const narrow = (request: Request) =>
    request.url().endsWith('/api/command') && request.postDataJSON().command === 'preview_time_value'
      && request.postDataJSON().range?.[0] === 0;
  await page.route('**/api/command', async (route) => {
    if (!narrow(route.request())) return route.continue();
    const response = await route.fetch();
    await held;
    await route.fulfill({ response });
  });
  await dialog.getByRole('spinbutton', { name: /From/ }).fill('0');
  const sent = page.waitForRequest(narrow);
  const late = page.waitForResponse((response) => narrow(response.request()));
  await preview.click();
  await sent;
  await dialog.getByRole('button', { name: /Full table/ }).click();
  await plot.locator('circle').nth(1).waitFor();
  release();
  await (await late).finished();
  await page.evaluate(() => new Promise<void>((done) => requestAnimationFrame(() => requestAnimationFrame(() => done()))));
  assert.equal(await plot.locator('circle').count(), 2);
  await page.unroute('**/api/command');
  await cells.nth(2).fill('9');
  await dialog.getByText('预览待更新').waitFor();
  assert.equal(await plot.count(), 0);
  await cells.nth(2).press('Control+z');
  assert.equal(await cells.nth(2).inputValue(), '0.10000000025');
  await cells.nth(2).fill('-0.9999999999');
  await mode.selectOption('natural_cubic');
  await mode.press('Control+z');
  assert.ok(!commands.includes('undo'));
  await dialog.getByText('预览待更新').waitFor();
  await preview.click();
  await dialog.getByRole('alert').filter({ hasText: /第 2 行/ }).waitFor();
  assert.equal(await plot.count(), 0);
  assert.equal(await cells.nth(2).inputValue(), '-0.9999999999');
  assert.ok(!commands.includes('set_property'));
  await apply.click();
  await dialog.getByText('预览待更新').waitFor();
  await dialog.getByRole('alert').filter({ hasText: /第 2 行/ }).waitFor();
  assert.equal(await cells.nth(2).inputValue(), '-0.9999999999');
  await cells.nth(2).fill('0.10000000025');
  await apply.click();
  await property.getByText('自然三次样条').waitFor();
  assert.equal(commands.filter((c) => c === 'set_property').length, 2);

  await edit.click();
  await mode.selectOption('');
  const constant = dialog.getByRole('textbox');
  assert.equal(await constant.inputValue(), '');
  await constant.fill('7');
  await mode.selectOption('natural_cubic');
  assert.equal(await cells.last().inputValue(), '-20');
  await mode.selectOption('');
  assert.equal(await constant.inputValue(), '7');
  await apply.click();
  await dialog.getByRole('button', { name: /Confirm replacement/ }).click();
  await property.locator('input').waitFor();
  assert.equal(await property.locator('input').inputValue(), '7');
  await page.getByRole('button', { name: /Undo 撤销/ }).click();
  await property.getByText('自然三次样条').waitFor();
  await edit.click();
  await cells.first().fill('-3');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'detached' });
  await property.locator('button:focus').waitFor();
  await page.getByRole('button', { name: 'Save 保存', exact: true }).click();
  await page.getByRole('status', { name: /Unsaved changes/ }).waitFor({ state: 'hidden' });
  const saved = await readJson(join(directory, file));
  assert.deepEqual(saved.model.vehicle_definition.force_elements[0].force_newtons, {
    interpolation: 'natural_cubic', points: [{ time_seconds: -1, value: .5 }, { time_seconds: .10000000025, value: -20 }],
  });
  await page.getByRole('button', { name: /New \/ Open/ }).click();
  const project = page.getByRole('button', { name: 'single_body', exact: true });
  await project.click();
  await project.waitFor({ state: 'hidden' });
  await page.locator('[data-row="force_elements"] .row-label').click();
  await page.locator('[data-element="prescribed_force:load"] .row-label').click();
  await edit.click();
  assert.equal(await cells.nth(2).inputValue(), '0.10000000025');
  await apply.click();
  await dialog.waitFor({ state: 'detached' });
  assert.equal(commands.filter((c) => c === 'set_property').length, 3);
});
