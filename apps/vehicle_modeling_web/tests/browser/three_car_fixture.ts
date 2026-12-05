import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import type { Page } from 'playwright-core';

import { bundledDataRoot } from '../../server/vehicle_modeling_server_command_line.ts';
import type { DefinitionReference } from '../../src/service/vehicle_modeling_service_protocol.ts';

export const readJson = (file: string) => readFile(file, 'utf8').then(JSON.parse);

export async function openThreeCarProject(
  { page, origin, directory }: { page: Page; origin: string; directory: string },
  definition: DefinitionReference = { data_file: 'vehicle_library/gz18/subsystem.json' },
) {
  const project = await readJson(join(bundledDataRoot, 'vehicle_library/gz18/consists/three_car.json'));
  for (const car of project.model.subsystems) car.definition = definition;
  project.run = await readJson(join(bundledDataRoot, 'tests/vehicle_project/subsystems/rail_run.json'));
  project.run.simulation.duration_nanoseconds = 50_000_000;
  project.run.simulation.frame_period_nanoseconds = 10_000_000;
  const file = join(directory, 'three_car.vehicle_project.json');
  await writeFile(file, JSON.stringify(project));
  await page.setViewportSize({ width: 1727, height: 880 });
  await page.goto(origin);
  await page.getByRole('button', { name: 'three_car', exact: true }).click();
  await page.getByRole('button', { name: /Check passed/ }).waitFor();
  return file;
}

export async function pickMiddleBogie(page: Page, middleInstance: string) {
  const address = `${middleInstance}/front_bogie_frame`;
  await page.getByRole('button', { name: /Side 侧视/ }).click();
  const canvas = page.locator('canvas');
  const box = await canvas.boundingBox();
  assert.ok(box);
  // Zoom onto the second car's front bogie and pick its visible running gear.
  await page.mouse.move(box.x + box.width * 0.392, box.y + box.height * 0.503);
  await page.mouse.wheel(0, -2400);
  const bogie = { x: box.width * 0.406, y: box.height * 0.506 };
  await canvas.hover({ position: bogie });
  await page.locator('.hover-label:visible').filter({ hasText: `Rigid body · ${address}` }).waitFor();
  await canvas.click({ position: bogie });
  const selected = page.locator('.tree-row .row-label[aria-current="true"]');
  await page.locator(`[data-element="rigid_body:${address}"] [aria-current="true"]`).waitFor();
  await page.locator('.selection-name').filter({ hasText: address }).waitFor();
  assert.equal(await selected.count(), 1);
  // The properties panel can move the centre of the view after the pick.
  const selectedBox = await canvas.boundingBox();
  assert.ok(selectedBox);
  return { address, canvas, bogie: { ...bogie, x: bogie.x + (selectedBox.width - box.width) / 2 } };
}
