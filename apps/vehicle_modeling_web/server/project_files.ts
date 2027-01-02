import { lstat, readdir, realpath, unlink } from 'node:fs/promises';
import { basename, isAbsolute, join, relative, resolve, sep } from 'node:path';

import { projectSuffix, type FileFolder } from '../src/service/project_job.ts';
import type { JsonLineCommandProcess } from './json_line_command_process.ts';

export const resultSuffix = '.orvd_result';

function browsable(name: string, projects: boolean) {
  return !name.endsWith(resultSuffix) && !name.endsWith('.partial') &&
    !(projects && (name === 'examples' || name === 'imports'));
}

/** Only descend through ordinary directories. Neither a junction nor a package is a folder in this browser. */
export async function managedDirectory(base: string, folder: string, projects = false) {
  if (typeof folder !== 'string') throw new Error('Choose a folder under Your projects · 请选择默认工程文件夹以内的位置');
  let directory = base;
  if (folder === '') return directory;
  for (const name of folder.split('/')) {
    if (!name || name === '.' || name === '..' || basename(name) !== name || !browsable(name, projects))
      throw new Error('Invalid project folder · 工程文件夹无效');
    directory = join(directory, name);
    if (!(await lstat(directory)).isDirectory()) throw new Error(`Not a project folder · 不是工程文件夹 ${directory}`);
  }
  return directory;
}

export async function browse(root: string, folder: string | null, projects = false) {
  const entries = await readdir(root, { withFileTypes: true });
  const folders = folder === null ? [] : entries.filter(item => item.isDirectory() && browsable(item.name, projects))
    .map(item => item.name).sort();
  const location: FileFolder = { root, folder, folders };
  return { location, entries };
}

export function relativeFolder(base: string, directory: string): string | null {
  const path = relative(base, directory);
  return isAbsolute(path) || path === '..' || path.startsWith('..' + sep) ? null : path.split(sep).join('/');
}

export async function openProjectFile(service: JsonLineCommandProcess): Promise<string | null> {
  const answer = JSON.parse(await service.exchange(JSON.stringify({ command: 'get_session' })));
  if (!answer.ok) throw new Error(answer.error.message);
  const { source_file, vehicle_project_file: file } = answer.result;
  if (source_file) return resolve(source_file);
  return file ? resolve(file.directory, file.name + projectSuffix) : null;
}

export async function projectList(service: JsonLineCommandProcess, base: string, folder: string, id: unknown) {
  const root = await managedDirectory(base, folder, true);
  const { location, entries } = await browse(root, folder, true);
  const line = await service.exchange(JSON.stringify({ id, command: 'list_vehicle_projects', directory: location.root }));
  const answer = JSON.parse(line);
  if (answer.ok) {
    const ordinary = new Set(entries.filter(item => item.isFile()).map(item => item.name));
    answer.result.vehicle_projects = answer.result.vehicle_projects.filter((name: string) => ordinary.has(name + projectSuffix));
    answer.result.location = location;
  }
  return answer;
}

export async function sameFile(left: string | null, right: string) {
  if (!left) return false;
  if (relative(left, right) === '') return true;
  const actual = await realpath(left).catch(() => null);
  return actual !== null && relative(actual, await realpath(right)) === '';
}

export async function deleteProject(service: JsonLineCommandProcess, base: string, folder: string, name: string, running: string | null) {
  const list = await projectList(service, base, folder, null);
  if (!list.ok || !list.result.vehicle_projects.includes(name))
    throw new Error('Project file is no longer listed · 当前文件夹中没有此工程文件');
  const path = join(list.result.location.root, name + projectSuffix);
  if (await sameFile(await openProjectFile(service), path))
    throw new Error(`${name} is open. Switch projects or save as a different file first. · 工程已打开，请先切换工程或另存为其他文件。`);
  if (await sameFile(running, path))
    throw new Error(`${name} is in use. Wait for the computation to finish or cancel it. · 工程正在后台计算，请等待计算结束或先取消计算。`);
  await unlink(path);
}
