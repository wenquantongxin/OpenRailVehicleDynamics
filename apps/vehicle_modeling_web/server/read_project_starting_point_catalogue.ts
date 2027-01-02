import { readFile } from 'node:fs/promises';
import { dirname, resolve } from 'node:path';

import type { BilingualTitle } from '../src/service/vehicle_modeling_service_protocol.ts';

/** Template and settings paths are relative to the catalogue; example files and mechanisms belong to the data root. */
export interface ProjectStartingPointCatalogueEntry {
  name: string;
  /** PNG file name under the web application's starting-points directory. */
  thumbnail: string;
  title: BilingualTitle;
  description: BilingualTitle;
  category: BilingualTitle;
  exampleResources?: string[];
  open: { command: string; arguments: Readonly<Record<string, string | null>> };
}

function refused(what: string, problem: string): Error {
  return new Error(`project starting point catalogue: ${what} ${problem}`);
}

function fieldsOf(value: unknown, keys: readonly string[], what: string): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw refused(what, 'is not an object');
  const fields = value as Record<string, unknown>;
  for (const key of Object.keys(fields)) {
    if (!keys.includes(key)) throw refused(what, `has the unknown key '${key}'`);
  }
  for (const key of keys) {
    if (!(key in fields)) throw refused(what, `lacks '${key}'`);
  }
  return fields;
}

function list(value: unknown, what: string): unknown[] {
  if (!Array.isArray(value)) throw refused(what, 'is not a list');
  return value;
}

function text(value: unknown, what: string): string {
  if (typeof value !== 'string' || value.trim() === '') throw refused(what, 'is not a non-empty string');
  return value;
}

function bilingual(value: unknown, what: string): BilingualTitle {
  const fields = fieldsOf(value, ['en', 'zh'], what);
  return { en: text(fields['en'], `${what}.en`), zh: text(fields['zh'], `${what}.zh`) };
}

function openingOf(value: unknown, what: string, catalogueDirectory: string, dataRoot: string): Pick<ProjectStartingPointCatalogueEntry, 'open' | 'exampleResources'> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw refused(what, 'is not an object');
  const kinds = Object.keys(value);
  if (kinds.length !== 1) throw refused(what, "is not one of 'vehicle_project_template', 'mechanism' and 'example'");
  const kind = kinds[0]!;
  const source = (value as Record<string, unknown>)[kind];
  const path = (fields: Record<string, unknown>, key: string): string => resolve(catalogueDirectory, text(fields[key], `${what}.${kind}.${key}`));
  if (kind === 'vehicle_project_template') {
    const fields = fieldsOf(source, ['directory', 'name'], `${what}.${kind}`);
    const name = text(fields['name'], `${what}.${kind}.name`);
    return { open: { command: 'new_project_from_template', arguments: { directory: path(fields, 'directory'), name } } };
  }
  if (kind === 'mechanism') {
    const at = `${what}.${kind}`;
    const hasDirectory = typeof source === 'object' && source !== null && 'directory' in source;
    const fields = fieldsOf(source, hasDirectory ? ['directory', 'name'] : ['name'], at);
    const name = text(fields['name'], `${at}.name`);
    let directory = name;
    if (hasDirectory) {
      directory = text(fields['directory'], `${at}.directory`);
      if (directory === '.' || directory === '..' || /[\\/]|^[A-Za-z]:/.test(directory)) {
        throw refused(`${at}.directory`, 'must be a single directory name');
      }
    }
    return { open: { command: 'new_project_from_template', arguments: { directory: resolve(dataRoot, 'mechanism_library', directory), name } } };
  }
  if (kind === 'example') {
    const fields = fieldsOf(source, ['file', 'resources', 'run_template_path', 'simulation_settings_path'], `${what}.${kind}`);
    return {
      exampleResources: list(fields.resources, `${what}.${kind}.resources`).map((item) => text(item, `${what}.${kind}.resources`)),
      open: {
        command: 'new_project_from_example',
        arguments: {
          file: text(fields.file, `${what}.${kind}.file`),
          run_template_path: path(fields, 'run_template_path'),
          simulation_settings_path: path(fields, 'simulation_settings_path'),
        },
      },
    };
  }
  throw refused(what, `has the unknown kind of source '${kind}'`);
}

export function parseProjectStartingPointCatalogue(catalogueText: string, catalogueDirectory: string, dataRoot: string): ProjectStartingPointCatalogueEntry[] {
  let listed: unknown;
  try {
    listed = JSON.parse(catalogueText);
  } catch (error) {
    throw refused('the file', `is not JSON: ${error instanceof Error ? error.message : String(error)}`);
  }
  const catalogue = fieldsOf(listed, ['starting_points'], 'the file');
  const names = new Set<string>();
  return list(catalogue.starting_points, 'starting_points').map((entry, index): ProjectStartingPointCatalogueEntry => {
    const fields = fieldsOf(entry, ['name', 'thumbnail', 'title', 'description', 'category', 'source'], `entry ${index}`);
    const name = text(fields['name'], `entry ${index}.name`);
    if (names.has(name)) throw refused(`'${name}'`, 'is listed twice');
    names.add(name);
    const thumbnail = text(fields.thumbnail, `${name}.thumbnail`);
    if (!/^[A-Za-z0-9_-]+\.png$/.test(thumbnail)) throw refused(`${name}.thumbnail`, 'must be a PNG file name');
    return {
      name,
      thumbnail,
      title: bilingual(fields['title'], `${name}.title`),
      description: bilingual(fields['description'], `${name}.description`),
      category: bilingual(fields['category'], `${name}.category`),
      ...openingOf(fields.source, `${name}.source`, catalogueDirectory, dataRoot),
    };
  });
}

export async function readProjectStartingPointCatalogue(path: string, dataRoot: string): Promise<ProjectStartingPointCatalogueEntry[]> {
  return parseProjectStartingPointCatalogue(await readFile(path, 'utf8'), dirname(path), dataRoot);
}
