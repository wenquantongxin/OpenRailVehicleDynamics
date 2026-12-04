import { existsSync } from 'node:fs';
import { readdir } from 'node:fs/promises';
import { join } from 'node:path';

export interface ProjectResultLocation {
  resultsRoot?: string;
  /** Folder for unsaved projects and for the interface's file commands. */
  vehicleProjectsDirectory: string;
}

export function projectResultsRoot(options: ProjectResultLocation, projectDirectory?: string): string {
  return options.resultsRoot ?? join(projectDirectory ?? options.vehicleProjectsDirectory, 'simulation_results');
}

export function jobResultDirectoryName(sequence: number): string {
  return `${new Date().toISOString().replaceAll(':', '-')}-${sequence}`;
}

/** Published jobs have a UTC timestamp and sequence for a name. */
export async function listProjectResults(root: string) {
  const results: { project_name: string; result_directory: string }[] = [];
  if (!existsSync(root)) return results;
  for (const project of await readdir(root, { withFileTypes: true })) {
    if (!project.isDirectory()) continue;
    const folder = join(root, project.name);
    for (const run of await readdir(folder, { withFileTypes: true })) {
      if (run.isDirectory() && /^\d{4}-\d\d-\d\dT\d\d-\d\d-\d\d\.\d{3}Z-\d+$/.test(run.name)) {
        results.push({ project_name: project.name, result_directory: join(folder, run.name) });
      }
    }
  }
  return results.sort((left, right) => left.result_directory.localeCompare(right.result_directory));
}
