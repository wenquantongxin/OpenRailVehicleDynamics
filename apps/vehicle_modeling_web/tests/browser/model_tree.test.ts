import assert from 'node:assert/strict';
import { test } from 'node:test';

import { modelingBrowser } from './modeling_browser.ts';

test('unavailable tree rows disclose their notes without changing the selection', async (t) => {
  const { page, origin } = await modelingBrowser(t);
  await page.goto(`${origin}/?starting_point=single_body&select=rigid_body:body`);
  const mass = page.locator('[data-property="mass_kilograms"] input');
  await mass.waitFor();
  const tree = page.getByRole('navigation', { name: 'Model tree' });
  await tree.locator('[data-row="globals"] .row-toggle').click();

  for (const [key, description] of [
    ['constraints', '闭合运动链的约束。'],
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
