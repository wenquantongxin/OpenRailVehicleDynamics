import { readFile } from 'node:fs/promises';
import { dirname, resolve } from 'node:path';

// The catalogue declares choice parameters once, then lists the starting points
// and the parameters each offers. Each parameter names a service command that
// lists its options and the label selected by default. Source paths are relative
// to the catalogue. Opening uses the fixed source arguments and the chosen values.

export interface BilingualCatalogueText {
  en: string;
  zh: string;
}

export interface CatalogueParameter {
  name: string;
  title: BilingualCatalogueText;
  options_command: string;
  default_label: string;
}

/** A catalogue entry with its source paths resolved and its declared choice parameters. */
export interface ProjectStartingPointCatalogueEntry {
  name: string;
  title: BilingualCatalogueText;
  description: BilingualCatalogueText;
  category: BilingualCatalogueText;
  open: { command: string; arguments: Readonly<Record<string, string | null>>; parameters: CatalogueParameter[] };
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

function bilingual(value: unknown, what: string): BilingualCatalogueText {
  const fields = fieldsOf(value, ['en', 'zh'], what);
  return { en: text(fields['en'], `${what}.en`), zh: text(fields['zh'], `${what}.zh`) };
}

/** The command that opens a source and its arguments, its paths made absolute against the catalogue's folder. */
function openingOf(value: unknown, what: string, catalogueDirectory: string): Omit<ProjectStartingPointCatalogueEntry['open'], 'parameters'> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw refused(what, 'is not an object');
  const kinds = Object.keys(value);
  if (kinds.length !== 1) throw refused(what, "is not one of 'vehicle_project_template' and 'vehicle_files'");
  const kind = kinds[0]!;
  const source = (value as Record<string, unknown>)[kind];
  const path = (fields: Record<string, unknown>, key: string): string => resolve(catalogueDirectory, text(fields[key], `${what}.${kind}.${key}`));
  if (kind === 'vehicle_project_template') {
    const fields = fieldsOf(source, ['directory', 'name'], `${what}.${kind}`);
    return { command: 'new_project_from_template', arguments: { directory: path(fields, 'directory'), name: text(fields['name'], `${what}.${kind}.name`) } };
  }
  if (kind === 'vehicle_files') {
    const fields = fieldsOf(source, ['simulation_settings_path', 'vehicle_definition_path', 'startup_state_path', 'contact_record_path', 'visual_definition_path'], `${what}.${kind}`);
    return {
      command: 'open_vehicle',
      arguments: {
        simulation_settings_path: path(fields, 'simulation_settings_path'),
        vehicle_definition_path: path(fields, 'vehicle_definition_path'),
        startup_state_path: path(fields, 'startup_state_path'),
        contact_record_path: path(fields, 'contact_record_path'),
        visual_definition_path: fields['visual_definition_path'] === null ? null : path(fields, 'visual_definition_path'),
      },
    };
  }
  throw refused(what, `has the unknown kind of source '${kind}'`);
}

export function parseProjectStartingPointCatalogue(catalogueText: string, catalogueDirectory: string): ProjectStartingPointCatalogueEntry[] {
  let listed: unknown;
  try {
    listed = JSON.parse(catalogueText);
  } catch (error) {
    throw refused('the file', `is not JSON: ${error instanceof Error ? error.message : String(error)}`);
  }
  const catalogue = fieldsOf(listed, ['parameters', 'starting_points'], 'the file');
  const parameters = new Map<string, CatalogueParameter>();
  for (const value of list(catalogue.parameters, 'parameters')) {
    const fields = fieldsOf(value, ['name', 'title', 'options_command', 'default_label'], 'parameter');
    const name = text(fields.name, 'parameter.name');
    if (parameters.has(name)) throw refused(`parameter '${name}'`, 'is listed twice');
    parameters.set(name, { name, title: bilingual(fields.title, `${name}.title`),
      options_command: text(fields.options_command, `${name}.options_command`),
      default_label: text(fields.default_label, `${name}.default_label`) });
  }
  const names = new Set<string>();
  return list(catalogue.starting_points, 'starting_points').map((entry, index): ProjectStartingPointCatalogueEntry => {
    const fields = fieldsOf(entry, ['name', 'title', 'description', 'category', 'source', 'parameters'], `entry ${index}`);
    const name = text(fields['name'], `entry ${index}.name`);
    if (names.has(name)) throw refused(`'${name}'`, 'is listed twice');
    names.add(name);
    return {
      name,
      title: bilingual(fields['title'], `${name}.title`),
      description: bilingual(fields['description'], `${name}.description`),
      category: bilingual(fields['category'], `${name}.category`),
      open: {
        ...openingOf(fields.source, `${name}.source`, catalogueDirectory),
        parameters: list(fields.parameters, `${name}.parameters`).map((value) => {
          const key = text(value, `${name}.parameters`);
          const parameter = parameters.get(key);
          if (!parameter) throw refused(`${name}.parameters`, `names unknown parameter '${key}'`);
          return parameter;
        }),
      },
    };
  });
}

export async function readProjectStartingPointCatalogue(path: string): Promise<ProjectStartingPointCatalogueEntry[]> {
  return parseProjectStartingPointCatalogue(await readFile(path, 'utf8'), dirname(path));
}

/** Resolve the choices through their catalogue-declared source before serving the starting points. */
export async function resolveStartingPointChoices(entries: readonly ProjectStartingPointCatalogueEntry[],
  listOptions: (command: string) => Promise<{ label: string; value: string }[]>) {
  const sources = new Map<string, ReturnType<typeof listOptions>>();
  const resolveParameter = async ({ name, title, options_command, default_label }: CatalogueParameter) => {
    const source = sources.get(options_command) ?? listOptions(options_command);
    sources.set(options_command, source);
    const options = await source;
    const selected = options.find((option) => option.label === default_label);
    if (!selected) throw refused(name, `has no default option '${default_label}' in '${options_command}'`);
    return { name, title, options, default_value: selected.value };
  };
  return Promise.all(entries.map(async ({ open, ...entry }) => ({
    ...entry, open: { ...open, parameters: await Promise.all(open.parameters.map(resolveParameter)) },
  })));
}
