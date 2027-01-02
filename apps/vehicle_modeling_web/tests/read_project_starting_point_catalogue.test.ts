import assert from 'node:assert/strict';
import { access } from 'node:fs/promises';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { test } from 'node:test';

import { parseProjectStartingPointCatalogue, readProjectStartingPointCatalogue } from '../server/read_project_starting_point_catalogue.ts';

// People write the catalogue, so it is read strictly and names each offending key.

const texts = {
  thumbnail: 'example.png',
  title: { en: 'Made-up A', zh: '虚构甲' },
  description: { en: 'A made-up one.', zh: '虚构的。' },
  category: { en: 'Made-up', zh: '虚构' },
};

const fromExample = {
  name: 'A',
  ...texts,
  source: {
    example: {
      run_template_path: '../templates/rail.json',
      simulation_settings_path: '../settings.json',
      file: 'library/a/model.json',
      resources: ['wheel.json'],
    },
  },
};

const fromTemplate = { name: 'T', ...texts, source: { vehicle_project_template: { directory: '../templates', name: 'made_up' } } };

const fromMechanism = { name: 'M', ...texts, source: { mechanism: { name: 'made_up' } } };

function parse(entries: unknown): ReturnType<typeof parseProjectStartingPointCatalogue> {
  return parseProjectStartingPointCatalogue(JSON.stringify({ starting_points: entries }), '/catalogues/apps', '/data');
}

test('entries are read in order with their texts; each opens by its kind of source’s command, vehicle files and mechanisms under the data root and templates relative to the catalogue', () => {
  const [a, t, m] = parse([fromExample, fromTemplate, fromMechanism]);
  assert.deepEqual(a, {
    name: 'A',
    ...texts,
    exampleResources: ['wheel.json'],
    open: {
      command: 'new_project_from_example',
      arguments: {
        run_template_path: '/catalogues/templates/rail.json',
        simulation_settings_path: '/catalogues/settings.json',
        file: 'library/a/model.json',
      },
    },
  });
  assert.deepEqual(t?.open, { command: 'new_project_from_template', arguments: { directory: '/catalogues/templates', name: 'made_up' } }, 'a template’s name is no path');
  assert.deepEqual(m?.open, { command: 'new_project_from_template', arguments: { directory: '/data/mechanism_library/made_up', name: 'made_up' } });
});

test('a catalogue that cannot be read whole is refused, naming the entry and the key', () => {
  const { resources: _, ...withoutResources } = fromExample.source.example;
  const { description: __, ...withoutDescription } = fromExample;
  for (const [entries, message] of [
    [{ ...fromExample }, /starting_points is not a list/],
    [[{ ...fromExample, colour: 'red' }], /entry 0 has the unknown key 'colour'/],
    [[withoutDescription], /entry 0 lacks 'description'/],
    [[{ ...fromExample, name: ' ' }], /entry 0\.name is not a non-empty string/],
    [[{ ...fromExample, category: { en: 'Made-up' } }], /A\.category lacks 'zh'/],
    [[{ ...fromExample, title: { en: 'A', zh: '甲', de: 'A' } }], /A\.title has the unknown key 'de'/],
    [[{ ...fromExample, source: {} }], /A\.source is not one of/],
    [[{ ...fromExample, source: { ...fromExample.source, ...fromTemplate.source } }], /A\.source is not one of/],
    [[{ ...fromExample, source: { blank_project: {} } }], /A\.source has the unknown kind of source 'blank_project'/],
    [[{ ...fromExample, source: { example: withoutResources } }], /A\.source\.example lacks 'resources'/],
    [[{ ...fromExample, source: { example: { ...fromExample.source.example, file: 3 } } }], /A\.source\.example\.file/],
    [[{ ...fromTemplate, source: { vehicle_project_template: { directory: '../templates' } } }], /T\.source\.vehicle_project_template lacks 'name'/],
    [[{ ...fromTemplate, source: { vehicle_project_template: { directory: '', name: 'made_up' } } }], /T\.source\.vehicle_project_template\.directory/],
    [[{ ...fromMechanism, source: { mechanism: { name: 'made_up', directory: '/data' } } }], /M\.source\.mechanism\.directory must be a single directory name/],
    [[fromExample, { ...fromTemplate, name: 'A' }], /'A' is listed twice/],
  ] as const) {
    assert.throws(() => parse(entries), message);
  }
  assert.throws(() => parseProjectStartingPointCatalogue('[{"name": "A",', '/catalogues/apps', '/data'), /project starting point catalogue: the file is not JSON/);
});

test('the catalogue’s templates and mechanisms are project files at hand, its vehicle examples come with their run and simulation settings', async () => {
  const path = fileURLToPath(new URL('../project_starting_point_catalogue.json', import.meta.url));
  const rootPath = (path: string) => fileURLToPath(new URL(`../../../${path}`, import.meta.url));
  const catalogue = await readProjectStartingPointCatalogue(path, rootPath(''));
  assert.deepEqual(catalogue.find(entry => entry.name === 'VTT')?.exampleResources, [
    'vehicle_definition.json', 'tyre_properties/vtt_reference_tyre.json', 'visualization/visual_definition.json',
  ]);
  const templates = catalogue.filter(entry => entry.open.command === 'new_project_from_template');
  const vehicles = catalogue.filter(entry => entry.open.command === 'new_project_from_example');
  assert.ok(templates.length > 0 && vehicles.length > 0);
  for (const { name, open } of templates) {
    assert.equal(open.arguments.name, name);
    await access(join(open.arguments.directory!, `${name}.vehicle_project.json`));
  }
  for (const vehicle of vehicles) {
    const template = vehicle.name === 'VTT' ? 'empty_road' : 'empty_rail';
    assert.equal(vehicle.open.arguments.run_template_path, rootPath(`apps/vehicle_modeling_web/project_templates/${template}.vehicle_project.json`));
    const simulation = vehicle.name === 'three_car' ? 'gz18' : vehicle.name.toLowerCase();
    assert.equal(vehicle.open.arguments.simulation_settings_path, rootPath(`apps/vehicle_modeling_web/project_templates/${simulation}.simulation.json`));
  }
});
