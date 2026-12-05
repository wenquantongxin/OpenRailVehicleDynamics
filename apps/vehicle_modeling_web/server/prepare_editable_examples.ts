import { existsSync } from 'node:fs';
import { copyFile, mkdir } from 'node:fs/promises';
import { dirname, join, resolve } from 'node:path';

import type { ProjectStartingPointCatalogueEntry } from './read_project_starting_point_catalogue.ts';

type PreparedStartingPoint = Omit<ProjectStartingPointCatalogueEntry, 'exampleResources'> & { example_file?: string };

/** Keep edited examples in the projects folder, filling each missing file from the data root. */
export async function prepareEditableExamples(catalogue: ProjectStartingPointCatalogueEntry[], dataRoot: string, examplesRoot: string): Promise<PreparedStartingPoint[]> {
  const prepared: PreparedStartingPoint[] = [];
  for (const { exampleResources, ...point } of catalogue) {
    if (exampleResources === undefined) {
      prepared.push(point);
      continue;
    }
    const args = point.open.arguments;
    const file = args.file!;
    for (const path of [file, ...exampleResources.map((resource) => join(dirname(file), resource))]) {
      const target = resolve(examplesRoot, path);
      if (existsSync(target)) continue;
      await mkdir(dirname(target), { recursive: true });
      await copyFile(resolve(dataRoot, path), target);
    }
    const example_file = resolve(examplesRoot, file);
    prepared.push({
      ...point,
      example_file,
      open: {
        command: point.open.command,
        arguments: { ...args, file: example_file },
      },
    });
  }
  return prepared;
}
