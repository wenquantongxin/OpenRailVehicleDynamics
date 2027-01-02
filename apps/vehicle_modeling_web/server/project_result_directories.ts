import { existsSync } from 'node:fs';
import { lstat, mkdir, readdir, readFile, rename, writeFile } from 'node:fs/promises';
import { basename, dirname, join, resolve } from 'node:path';

import type { ListedRun, ProjectJob, WebRun } from '../src/service/project_job.ts';

export interface ProjectResultLocation {
  resultsRoot?: string;
  /** Folder for unsaved projects and for the interface's file commands. */
  vehicleProjectsDirectory: string;
}

export function projectResultsRoot(options: ProjectResultLocation, projectDirectory?: string): string {
  return options.resultsRoot ?? join(projectDirectory ?? options.vehicleProjectsDirectory, 'simulation_results');
}

const runName = /^\d{4}-\d\d-\d\dT\d\d-\d\d-\d\d\.\d{3}Z-\d+$/;
const failureSuffix = '.failure_result.json';
const registration = 'web_run.json';

export function jobResultDirectoryName(startedAt: string, sequence: number): string {
  return `${startedAt.replaceAll(':', '-')}-${sequence}`;
}

function validRun(record: WebRun) {
  return record && typeof record.project_name === 'string' && record.project_name.length > 0 &&
    typeof record.started_at === 'string' && Number.isFinite(Date.parse(record.started_at)) &&
    typeof record.finished_at === 'string' && Number.isFinite(Date.parse(record.finished_at)) &&
    Number.isFinite(record.time_seconds) && Number.isFinite(record.end_time_seconds) &&
    (record.status === 'completed' ? record.reason === null && record.failure_stage === null :
      typeof record.reason === 'string' && (record.status === 'stopped_by_constraints' ? record.failure_stage === null :
        record.status === 'failed' && typeof record.failure_stage === 'string'));
}

async function writeRun(directory: string, record: WebRun) {
  if (!validRun(record)) throw new Error('incomplete computation record');
  const destination = join(directory, registration);
  const temporary = destination + '.tmp';
  if (existsSync(destination)) throw new Error('computation already registered');
  await writeFile(temporary, JSON.stringify(record, null, 2) + '\n', { flag: 'wx' });
  await rename(temporary, destination);
}

/** Add the web record only after publication. The native failure file is moved last, byte for byte. */
export async function registerRun(output: string, job: Omit<ProjectJob, 'current_project'>) {
  const times = { project_name: job.project_name, started_at: job.started_at, finished_at: new Date().toISOString() };
  if (job.failure_record) {
    const file = output + failureSuffix;
    if (resolve(job.failure_record) !== file || !(await lstat(file)).isFile()) throw new Error('unexpected failure archive');
    const failure = JSON.parse(await readFile(file, 'utf8'));
    if (failure.status !== 'FAILED') throw new Error('invalid failure archive');
    const directory = output + '.failed';
    const destination = join(directory, basename(file));
    job.time_seconds = failure.last_public_accepted_time_seconds;
    job.end_time_seconds = failure.requested_terminal_time_seconds;
    await mkdir(directory);
    await writeRun(directory, {
      ...times, status: 'failed', failure_stage: failure.failure_stage, reason: failure.original_message,
      time_seconds: failure.last_public_accepted_time_seconds, end_time_seconds: failure.requested_terminal_time_seconds,
    });
    await rename(file, destination);
    job.failure_record = destination;
  } else if (job.result_directory) {
    if (!(await lstat(join(output, 'COMPLETE'))).isFile() || job.time_seconds === null || job.end_time_seconds === null)
      throw new Error('incomplete result publication');
    await writeRun(output, {
      ...times, status: job.reason === null ? 'completed' : 'stopped_by_constraints',
      time_seconds: job.time_seconds, end_time_seconds: job.end_time_seconds, failure_stage: null, reason: job.reason,
    });
  }
}

// A missing or damaged registration doesn't prevent reading another result, or opening a directory by hand.
export async function readWebRun(directory: string): Promise<WebRun | null> {
  try {
    const file = join(directory, registration);
    if (!(await lstat(file)).isFile()) return null;
    const run: WebRun = JSON.parse(await readFile(file, 'utf8'));
    return validRun(run) ? run : null;
  } catch {
    return null;
  }
}

async function listedRun(directory: string): Promise<ListedRun | null> {
  const failed = directory.endsWith('.failed');
  const name = basename(directory, '.failed');
  if (!runName.test(name)) return null;
  const record = await readWebRun(directory);
  if (!record || record.project_name !== basename(dirname(directory)) || failed !== (record.status === 'failed')) return null;
  const file = join(directory, failed ? name + failureSuffix : 'COMPLETE');
  if (!await lstat(file).then(info => info.isFile(), () => false)) return null;
  return failed ? { ...record, result_directory: null, failure_record: file }
                : { ...record, result_directory: directory, failure_record: null };
}

export async function listProjectResults(root: string) {
  const results: ListedRun[] = [];
  if (!existsSync(root)) return results;
  for (const project of await readdir(root, { withFileTypes: true })) {
    if (!project.isDirectory()) continue;
    const folder = join(root, project.name);
    for (const run of await readdir(folder, { withFileTypes: true })) {
      if (!run.isDirectory()) continue;
      const record = await listedRun(join(folder, run.name));
      if (record) results.push(record);
    }
  }
  return results.sort((left, right) => right.started_at.localeCompare(left.started_at));
}

async function fileBytes(directory: string): Promise<number> {
  let bytes = 0;
  for (const item of await readdir(directory, { withFileTypes: true })) {
    const path = join(directory, item.name);
    if (item.isDirectory()) bytes += await fileBytes(path);
    if (item.isFile()) bytes += (await lstat(path)).size;
  }
  return bytes;
}

export async function runSize(root: string, path: string) {
  const directory = path.endsWith(failureSuffix) ? dirname(path) : path;
  const parent = dirname(directory);
  if (dirname(parent) === root && (await lstat(parent)).isDirectory() && (await lstat(directory)).isDirectory()) {
    const run = await listedRun(directory);
    if (run && (run.result_directory ?? run.failure_record) === path) return fileBytes(directory);
  }
  throw new Error('not a registered computation');
}
