import { constants, existsSync } from 'node:fs';
import { access, lstat, mkdir, readdir, readFile, rename, rm, writeFile } from 'node:fs/promises';
import { basename, dirname, join, resolve } from 'node:path';

import { projectSuffix, type Deletion, type ListedRun, type ProjectJob, type RunSelection, type WebRun } from '../src/service/project_job.ts';
import { resultSuffix } from './project_files.ts';

const failureSuffix = '.failure_result.json';
const registration = 'web_run.json';

export async function jobOutput(base: string, source: string | null, name: string, started: string) {
  const parent = source ? dirname(source) : base;
  const stem = source ? basename(source, projectSuffix) : name;
  const output = join(parent, stem + '.' + started.replaceAll(':', '-') + (source ? '' : '.draft') + resultSuffix);
  try {
    await access(parent, constants.W_OK | constants.X_OK);
  } catch {
    throw new Error(`Cannot write to ${parent}. Save the project as a new file first. · 无法在此处写入结果，请先另存到可写位置。`);
  }
  for (const path of [output, output + '.partial', output + failureSuffix, output + failureSuffix + '.partial']) {
    if (existsSync(path)) throw new Error(`Output path already exists · 结果路径已存在 ${path}`);
  }
  return output;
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
    const destination = join(output, 'failure_result.json');
    job.time_seconds = failure.last_public_accepted_time_seconds;
    job.end_time_seconds = failure.requested_terminal_time_seconds;
    await mkdir(output);
    await writeRun(output, {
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

async function listedRun(root: string, name: string): Promise<ListedRun | null> {
  if (basename(name) !== name || !name.endsWith(resultSuffix)) return null;
  const directory = join(root, name);
  if (!await lstat(directory).then(info => info.isDirectory(), () => false)) return null;
  const record = await readWebRun(directory);
  if (!record || new Date(record.started_at).toISOString() !== record.started_at) return null;
  const draft = name.endsWith('.draft' + resultSuffix);
  const tail = '.' + record.started_at.replaceAll(':', '-') + (draft ? '.draft' : '') + resultSuffix;
  const source = name.slice(0, -tail.length);
  if (!name.endsWith(tail) || !source || (draft && source !== record.project_name)) return null;
  const failed = record.status === 'failed';
  const file = join(directory, failed ? 'failure_result.json' : 'COMPLETE');
  if (!await lstat(file).then(info => info.isFile(), () => false)) return null;
  const run = { ...record, name, source, draft };
  return failed ? { ...run, result_directory: null, failure_record: file }
                : { ...run, result_directory: directory, failure_record: null };
}

export async function listProjectResults(root: string, entries: { name: string }[]) {
  const results: ListedRun[] = [];
  for (const { name } of entries) {
    const run = await listedRun(root, name);
    if (run) results.push(run);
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

export async function runSize(root: string, name: string) {
  if (!await listedRun(root, name)) throw new Error('not a registered computation');
  return fileBytes(join(root, name));
}

export async function deleteResults(root: string, items: RunSelection[], active: string | null,
  release: (path: string) => Promise<void>) {
  const outcomes: Deletion[] = [];
  for (const item of items) {
    const path = join(root, basename(item.name));
    try {
      const run = await listedRun(root, item.name);
      if (!run || run.started_at !== item.started_at || run.finished_at !== item.finished_at || run.status !== item.status)
        throw new Error('Record missing, incomplete or changed · 记录不存在、不完整或已改变');
      if (path === active) throw new Error('Publication still in progress · 正在发布结果');
      await release(path);
      await rm(path, { recursive: true });
      outcomes.push({ path, error: null });
    } catch (error) {
      outcomes.push({ path, error: error instanceof Error ? error.message : String(error) });
    }
  }
  return outcomes;
}
