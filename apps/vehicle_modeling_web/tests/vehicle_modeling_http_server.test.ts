import assert from 'node:assert/strict';
import { access, chmod, mkdir, mkdtemp, readdir, readFile, rm, stat, writeFile } from 'node:fs/promises';
import type { AddressInfo } from 'node:net';
import { tmpdir } from 'node:os';
import { basename, join, relative, resolve } from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { createServer as createViteServer } from 'vite';

import { apiFailure, modelConversation } from '../server/assistant_models.ts';
import { createAssistantService } from '../server/assistant_service.ts';
import { readProjectStartingPointCatalogue, type ProjectStartingPointCatalogueEntry } from '../server/read_project_starting_point_catalogue.ts';
import type { TerminalConversation } from '../server/terminal_conversation.ts';
import { startVehicleModelingHttpServer } from '../server/vehicle_modeling_http_server.ts';
import { fetchProjectStartingPoints } from '../src/service/fetch_project_starting_points.ts';
import { modellingServerProxy } from '../vite.config.ts';

// The server against a stand-in service: a child process that notes that it
// started, answers each line after a delay the request chooses, says how many
// requests it held when one arrived and how many it has received, and ends
// with a chosen exit code on request.

const fakeServiceSource = `
require('node:fs').appendFileSync(require('node:path').join(__dirname, 'started.txt'), JSON.stringify(process.argv.slice(2)) + '\\n');
const lines = require('node:readline').createInterface({ input: process.stdin });
let held = 0;
let received = 0;
lines.on('line', (line) => {
  const request = JSON.parse(line);
  if (request.command === 'end') process.exit(request.code);
  const heldOnArrival = held++;
  const receivedSoFar = ++received;
  setTimeout(() => {
    held--;
    process.stdout.write(JSON.stringify({ id: request.id, ok: true, request, heldOnArrival, received: receivedSoFar }) + '\\n');
  }, request.delay ?? 0);
});
`;

const startingPoints: ProjectStartingPointCatalogueEntry[] = [
  {
    name: 'T',
    thumbnail: 't.png',
    title: { en: 'Template T', zh: '模板 T' },
    description: { en: 'A made-up template.', zh: '虚构模板。' },
    category: { en: 'Made-up', zh: '虚构' },
    open: { command: 'new_project_from_template', arguments: { directory: '/templates', name: 't' } },
  },
  {
    name: 'A',
    thumbnail: 'a.png',
    title: { en: 'Vehicle A', zh: '车辆 A' },
    description: { en: 'A made-up vehicle.', zh: '虚构车辆。' },
    category: { en: 'Other made-up', zh: '其他虚构' },
    open: {
      command: 'open_vehicle',
      arguments: { vehicle_definition_path: '/a.json', startup_state_path: '/a_start.json', contact_record_path: '/a_contact.json', visual_definition_path: null },
    },
  },
];

/** A temporary folder holding the stand-in service, a dist/ with one page, a file beside it, and a folder of projects. */
async function serverFiles() {
  const directory = await mkdtemp(join(tmpdir(), 'orvd-modelling-server-'));
  const servicePath = join(directory, 'fake_service.cjs');
  await writeFile(servicePath, `#!${process.execPath}\n${fakeServiceSource}`);
  await chmod(servicePath, 0o755);
  const staticDirectory = join(directory, 'dist');
  await mkdir(staticDirectory);
  await writeFile(join(staticDirectory, 'index.html'), '<title>modelling</title>');
  await writeFile(join(directory, 'secret.txt'), 'outside dist');
  const vehicleProjectsDirectory = join(directory, 'projects');
  await mkdir(vehicleProjectsDirectory);
  return { directory, options: { servicePath, dataRoot: directory, host: '127.0.0.1', port: 0, staticDirectory, startingPoints, vehicleProjectsDirectory, terminal: null } };
}

/** The person at the terminal, answering the questions with the answers given, in turn; what was asked and told is kept. */
function personAnswering(...answers: (string | null)[]) {
  const asked: string[] = [];
  const told: string[] = [];
  const terminal: TerminalConversation = {
    ask: async (question) => {
      asked.push(question);
      return answers.shift() ?? null;
    },
    tell: (line) => {
      told.push(line);
    },
  };
  return { terminal, asked, told };
}

/** How many times the stand-in service has started. */
async function serviceStarts(directory: string): Promise<number> {
  const started = await readFile(join(directory, 'started.txt'), 'utf8').catch(() => '');
  return started.split('\n').filter((line) => line !== '').length;
}

async function fixture() {
  const { directory, options } = await serverFiles();
  const endings: string[] = [];
  const server = await startVehicleModelingHttpServer(options, (ending) => endings.push(ending));
  const origin = `http://127.0.0.1:${server.port}`;
  return { directory, server, origin, endings, vehicleProjectsDirectory: options.vehicleProjectsDirectory };
}

function command(origin: string, body: string, signal?: AbortSignal): Promise<Response> {
  return fetch(`${origin}/api/command`, { method: 'POST', body, signal });
}

function commandFromPage(target: string, pageOrigin: string, id: number): Promise<Response> {
  return fetch(`${target}/api/command`, { method: 'POST', headers: { Origin: pageOrigin }, body: JSON.stringify({ id, command: 'echo' }) });
}

test('both model streams pair the page receipt with the tool call and never retry a dropped reply', async t => {
  const actions = [{ op: 'click', target: 3, value: '' }, { op: 'wait', target: 0, value: 'sample' },
    { op: 'read', target: 0, value: 'table1 400' }];
  const usage = { input_tokens: 10, output_tokens: 5 };
  const { directory, options } = await serverFiles();
  t.after(() => rm(directory, { recursive: true, force: true }));
  const assistantConfig = join(directory, 'models.json');
  const apiKey = 'fixture-secret';
  await writeFile(assistantConfig, JSON.stringify({
    anthropic: { model: 'claude-sonnet-5-6', effort: 'medium', api_key: apiKey },
    openai: { model: 'test-model', effort: 'low', api_key: apiKey },
  }));
  const { providers } = await createAssistantService({ ...options, assistantConfig, assistantRecords: join(directory, 'records') });
  assert.deepEqual(providers, [
    { provider: 'anthropic', model: 'claude-sonnet-5-6', effort: 'medium' },
    { provider: 'openai', model: 'test-model', effort: 'low' },
  ]);
  for (const { provider, model, effort } of providers) {
    const requests: string[] = [];
    let reply = 'tool';
    const chat = modelConversation(provider, { apiKey, model, effort }, async (_, init) => {
      requests.push(String(init?.body));
      if (reply === 'offline') throw new Error('disconnected');
      if (reply === '400' || reply === '401' || reply === '403') {
        const error = { type: 'invalid_request_error', message: 'retention setting rejected ' + apiKey };
        return Response.json({ error }, { status: Number(reply) });
      }
      const events = reply === 'refusal' ? [
        { type: 'message_start', message: { role: 'assistant', content: [], usage } },
        { type: 'message_delta', delta: { stop_reason: 'refusal' }, usage }, { type: 'message_stop' },
      ] : provider === 'anthropic' ? [
        { type: 'message_start', message: { role: 'assistant', content: [], usage } },
        { type: 'content_block_start', index: 0, content_block: { type: 'tool_use', id: 'abc', name: 'page_actions', input: {} } },
        { type: 'content_block_delta', index: 0, delta: { type: 'input_json_delta', partial_json: JSON.stringify({ actions }) } },
        { type: 'content_block_stop', index: 0 },
        { type: 'message_delta', delta: { stop_reason: 'tool_use' }, usage },
        { type: 'message_stop' },
      ] : [{ type: 'response.completed', response: { output: [
        { type: 'reasoning', summary: [], encrypted_content: 'opaque' },
        { type: 'function_call', id: 'item', call_id: 'abc', name: 'page_actions', arguments: JSON.stringify({ actions }) },
      ] } }];
      return new Response(events.map(e => `event: ${e.type}\ndata: ${JSON.stringify(e)}\n\n`).join(''),
        { headers: { 'Content-Type': 'text/event-stream' } });
    });
    chat.add('Open');
    const respond = () => chat.respond(new AbortController().signal, () => {});
    const answer = await respond();
    assert.deepEqual(answer.call, { id: 'abc', actions });
    assert.ok(!JSON.stringify(answer).includes('opaque'));
    chat.add('computing', answer.call.id, 'How far along?');
    reply = 'offline';
    await assert.rejects(respond());
    assert.equal(requests.length, 2);
    const request = JSON.parse(requests[1]!);
    assert.equal(request.model, model);
    if (provider === 'anthropic') {
      assert.equal(request.output_config.effort, effort);
      assert.equal(request.max_tokens, 128000);
      assert.equal(request.cache_control.type, 'ephemeral');
      assert.deepEqual(request.messages.at(-1).content, [
        { type: 'tool_result', tool_use_id: 'abc', content: 'computing' },
        { type: 'text', text: 'How far along?' },
      ]);
      reply = 'refusal';
      assert.match((await respond()).text, /Request declined/);
      chat.add('A different question');
    } else {
      assert.equal(request.reasoning.effort, effort);
      assert.equal(request.input.at(-4).encrypted_content, 'opaque');
      assert.deepEqual(request.input.slice(-2), [
        { type: 'function_call_output', call_id: 'abc', output: 'computing' },
        { role: 'user', content: 'How far along?' },
      ]);
    }
    const diagnostic = (error: unknown) => apiFailure(error, apiKey);
    reply = '400';
    const message = await respond().catch(diagnostic);
    assert.equal(typeof message, 'string');
    assert.match(String(message), /invalid_request_error[\s\S]*retention setting rejected/);
    assert.ok(!String(message).includes(apiKey));
    if (provider === 'anthropic') assert.match(JSON.parse(requests.at(-1)!).messages.at(-2).content, /Request declined/);
    for (reply of ['401', '403']) {
      assert.equal(await respond().catch(diagnostic), 'Access denied · 请检查密钥和型号权限');
    }
  }
});

test('commands are relayed one at a time, each answered with its own answer line', { timeout: 10000 }, async () => {
  const { directory, server, origin } = await fixture();
  try {
    // Later requests answer sooner: only strict one-at-a-time relaying keeps every answer with its request.
    const answers = await Promise.all(
      Array.from({ length: 12 }, async (_, id) => (await command(origin, JSON.stringify({ id, command: 'echo', delay: 24 - 2 * id }))).json()),
    );
    answers.forEach((answer, id) => {
      assert.equal(answer.id, id);
      assert.equal(answer.heldOnArrival, 0);
    });
    // A request laid out over several lines still reaches the service as one line.
    const spread = await (await command(origin, '{\n  "id": 99,\n  "command": "echo",\n  "nested": {"a": [1,\n 2]}\n}')).json();
    assert.deepEqual(spread.request, { id: 99, command: 'echo', nested: { a: [1, 2] } });
    assert.equal((await command(origin, 'not json')).status, 400);
  } finally {
    await server.close();
    await rm(directory, { recursive: true, force: true });
  }
});

test('cataloguing results needs no reader and an edit is answered during a curve query', { timeout: 10000 }, async (t) => {
  const { directory, options } = await serverFiles();
  t.after(() => rm(directory, { recursive: true, force: true }));
  const resultCommand = join(directory, 'read-result.cjs');
  const server = await startVehicleModelingHttpServer({ ...options, resultCommand }, (ending) => assert.fail(ending));
  const origin = `http://127.0.0.1:${server.port}`;
  const post = async (request: object) => (await command(origin, JSON.stringify(request))).json();
  const resultDirectory = join(options.vehicleProjectsDirectory, 'example.2026-12-04T06-24-00.179Z.orvd_result');
  const stopped = join(directory, 'reader-ended');
  try {
    assert.deepEqual((await post({ command: 'list_results', folder: '', id: 1 })).result.results, []);
    await mkdir(resultDirectory, { recursive: true });
    await mkdir(`${resultDirectory}.partial`);
    const run = { project_name: 'example', started_at: '2026-12-04T06:24:00.179Z', finished_at: '2026-12-04T06:24:01.179Z',
      status: 'completed', reason: null, failure_stage: null, time_seconds: 2, end_time_seconds: 2 };
    await writeFile(join(resultDirectory, 'web_run.json'), JSON.stringify(run));
    assert.deepEqual((await post({ command: 'list_results', folder: '', id: 2 })).result.results, []);
    await writeFile(join(resultDirectory, 'COMPLETE'), '2 samples\n');
    assert.deepEqual((await post({ command: 'list_results', folder: '', id: 2 })).result.results, [
      { ...run, name: basename(resultDirectory), source: 'example', draft: false, result_directory: resultDirectory, failure_record: null },
    ]);
    // The reader can finish its query only after the modelling process has answered an edit.
    await writeFile(resultCommand, `#!${process.execPath}
const lines = require('node:readline').createInterface({ input: process.stdin });
lines.on('line', async (line) => {
  const query = JSON.parse(line);
  const edit = await fetch(${JSON.stringify(origin + '/api/command')}, {
    method: 'POST', body: JSON.stringify({ command: 'set_property', id: 4 }),
  });
  console.log(JSON.stringify({ id: query.id, directory: query.result_directory, edit: (await edit.json()).request }));
});
lines.on('close', () => require('node:fs').writeFileSync(${JSON.stringify(stopped)}, 'EOF'));
`, { mode: 0o755 });
    assert.deepEqual(await post({ command: 'read_curves', id: 3, result_directory: resultDirectory }), {
      id: 3, directory: resultDirectory, edit: { command: 'set_property', id: 4 },
    });
    const chosen = { ...run, name: basename(resultDirectory) };
    const deleted = await post({ command: 'delete_results', folder: '', items: [
      { ...chosen, name: chosen.name + '.partial' }, { ...chosen, finished_at: run.started_at }, chosen,
    ] });
    assert.deepEqual(deleted.result.outcomes.map((item: { error: string | null }) => item.error === null), [false, false, true]);
    await stat(resultDirectory + '.partial');
    await assert.rejects(stat(resultDirectory), { code: 'ENOENT' });
    assert.equal(await readFile(stopped, 'utf8'), 'EOF');
  } finally {
    await server.close();
  }
  assert.equal(await readFile(stopped, 'utf8'), 'EOF');
});

test('the starting points with the commands that open them, the folder of projects and the built files are served; nothing else is', { timeout: 10000 }, async () => {
  const { directory, server, origin, vehicleProjectsDirectory } = await fixture();
  try {
    const offered = await fetchProjectStartingPoints(origin);
    assert.deepEqual(offered.map((entry) => entry.name), startingPoints.map((entry) => entry.name));
    assert.deepEqual(offered.map((entry) => entry.thumbnail), startingPoints.map((entry) => entry.thumbnail));
    assert.deepEqual(offered.map((entry) => entry.openArguments), startingPoints.map((entry) => entry.open.arguments));
    assert.deepEqual(await (await fetch(`${origin}/api/vehicle_projects_directory`)).json(), { directory: vehicleProjectsDirectory });
    assert.match(await (await fetch(`${origin}/?starting_point=A`)).text(), /modelling/);
    for (const path of ['/api/reference_vehicles', '/api/project_starting_points/A', '/api/other', '/%2e%2e/secret.txt', '/missing.js']) {
      assert.equal((await fetch(`${origin}${path}`)).status, 404, path);
    }
  } finally {
    await server.close();
    await rm(directory, { recursive: true, force: true });
  }
});

test('startup supplies the example files and a restart fills only the missing file', async (t) => {
  const { directory, options } = await serverFiles();
  t.after(() => rm(directory, { recursive: true, force: true }));
  const dataRoot = fileURLToPath(new URL('../../../', import.meta.url));
  const catalogue = await readProjectStartingPointCatalogue(fileURLToPath(new URL('../project_starting_point_catalogue.json', import.meta.url)), dataRoot);
  const examples = join(options.vehicleProjectsDirectory, 'examples');
  const start = () => startVehicleModelingHttpServer({ ...options, dataRoot, startingPoints: catalogue }, (ending) => assert.fail(ending));
  const first = await start();
  try {
    const entries = await readdir(examples, { recursive: true, withFileTypes: true });
    const files = entries.filter((entry) => entry.isFile());
    assert.equal(files.length, 17);
    for (const entry of files) {
      const file = join(entry.parentPath, entry.name);
      assert.deepEqual(await readFile(file), await readFile(resolve(dataRoot, relative(examples, file))));
    }
    const origin = `http://127.0.0.1:${first.port}`;
    const choices = await (await fetch(`${origin}/api/project_starting_points`)).json();
    assert.deepEqual(choices.map((entry: { name: string }) => entry.name), catalogue.map((entry) => entry.name));
    const paths = ['gz18/subsystem.json', 'gz18/consists/three_car.json', 'irw/subsystem.json', 'vtt/subsystem.json'].map((file) => join(examples, 'vehicle_library', file));
    const offered = choices.filter((entry: { example_file?: string }) => entry.example_file);
    assert.deepEqual(offered.map((entry: { example_file: string }) => entry.example_file), paths);
    assert.deepEqual(offered.map((entry: { open: { arguments: { file: string } } }) => entry.open.arguments.file), paths);
    for (const [id, name] of ['new_project_from_example', 'open_vehicle_project', 'add_instance', 'list_definitions'].entries()) {
      const request = { id, command: name };
      const reply = await (await command(origin, JSON.stringify(request))).json();
      assert.deepEqual(reply, { id, ok: true, request, heldOnArrival: 0, received: id + 1 });
    }
    assert.deepEqual(JSON.parse(await readFile(join(directory, 'started.txt'), 'utf8')),
      ['--data-root', dataRoot, '--examples-root', examples]);
  } finally {
    await first.close();
  }
  const edited = join(examples, 'vehicle_library/gz18/subsystem.json');
  const missing = 'vehicle_library/irw/visualization/visual_definition.json';
  await writeFile(edited, 'an edited example');
  await rm(join(examples, missing));
  const restarted = await start();
  try {
    assert.equal(await readFile(edited, 'utf8'), 'an edited example');
    assert.deepEqual(await readFile(join(examples, missing)), await readFile(join(dataRoot, missing)));
  } finally {
    await restarted.close();
  }
});

test('a missing folder of projects is created, parents included, when the person at the terminal answers yes, and the server starts', { timeout: 10000 }, async () => {
  const { directory, options } = await serverFiles();
  try {
    for (const [index, answer] of ['y', 'YES', ' Yes '].entries()) {
      const vehicleProjectsDirectory = join(directory, `absent_${index}`, 'projects');
      const person = personAnswering(answer);
      const server = await startVehicleModelingHttpServer({ ...options, vehicleProjectsDirectory, terminal: person.terminal }, () => {});
      try {
        assert.ok((await stat(vehicleProjectsDirectory)).isDirectory());
        assert.equal(person.asked.length, 1, 'asked once');
        const question = person.asked[0]!;
        assert.ok(question.includes(`'${vehicleProjectsDirectory}'`) && /[一-鿿]/.test(question) && question.endsWith('[y/N] '), question);
        assert.equal(person.told.length, 1);
        assert.ok(person.told[0]!.includes(`'${vehicleProjectsDirectory}'`), 'and says it created the folder');
        assert.deepEqual(await (await fetch(`http://127.0.0.1:${server.port}/api/vehicle_projects_directory`)).json(), { directory: vehicleProjectsDirectory });
      } finally {
        await server.close();
      }
    }
    assert.equal(await serviceStarts(directory), 3);
  } finally {
    await rm(directory, { recursive: true, force: true });
  }
});

test('the server does not start, says why, creates nothing and starts no service for a missing folder answered otherwise, a missing one with nobody to ask, or a file', { timeout: 10000 }, async () => {
  const { directory, options } = await serverFiles();
  const refusal = (path: string) => new RegExp(`the folder of vehicle projects '${path}' is not an existing directory`);
  try {
    const missing = join(directory, 'absent', 'projects');
    for (const answer of ['n', 'no', '', 'yess', null]) {
      const person = personAnswering(answer);
      await assert.rejects(startVehicleModelingHttpServer({ ...options, vehicleProjectsDirectory: missing, terminal: person.terminal }, () => {}), refusal(missing));
      assert.equal(person.asked.length, 1, `asked once, answered ${JSON.stringify(answer)}`);
      assert.deepEqual(person.told, []);
      await assert.rejects(access(join(directory, 'absent')), /ENOENT/, 'nothing is created');
    }
    await assert.rejects(startVehicleModelingHttpServer({ ...options, vehicleProjectsDirectory: missing, terminal: null }, () => {}), refusal(missing));
    await assert.rejects(access(join(directory, 'absent')), /ENOENT/, 'nothing is created');
    const file = join(directory, 'secret.txt');
    for (const person of [null, personAnswering('yes')]) {
      await assert.rejects(startVehicleModelingHttpServer({ ...options, vehicleProjectsDirectory: file, terminal: person?.terminal ?? null }, () => {}), refusal(file));
      assert.deepEqual(person?.asked ?? [], [], 'a file is refused without a question');
    }
    assert.equal(await serviceStarts(directory), 0, 'no service was started');
  } finally {
    await rm(directory, { recursive: true, force: true });
  }
});

test('a service that ends is reported once, with how it ended', { timeout: 10000 }, async () => {
  const { directory, server, origin, endings } = await fixture();
  const unanswered = new AbortController();
  try {
    command(origin, JSON.stringify({ id: 1, command: 'end', code: 3 }), unanswered.signal).catch(() => {});
    for (let wait = 0; wait < 100 && endings.length === 0; ++wait) await new Promise((done) => setTimeout(done, 20));
    assert.deepEqual(endings, ['exited with code 3']);
  } finally {
    unanswered.abort();
    await server.close();
    await rm(directory, { recursive: true, force: true });
  }
});

test('a command from a page of another origin is refused before it reaches the service', { timeout: 10000 }, async () => {
  const { directory, server, origin } = await fixture();
  try {
    assert.equal((await commandFromPage(origin, 'http://elsewhere.invalid', 1)).status, 403);
    assert.equal((await commandFromPage(origin, `http://localhost:${server.port}`, 2)).status, 403);
    assert.equal((await commandFromPage(origin, 'null', 3)).status, 403);
    const own = await (await commandFromPage(origin, origin, 4)).json();
    assert.equal(own.id, 4);
    assert.equal(own.received, 1, 'the refused commands never reached the service');
  } finally {
    await server.close();
    await rm(directory, { recursive: true, force: true });
  }
});

test('pages of the Vite development server reach the service through its proxy', { timeout: 10000 }, async () => {
  const { directory, server, origin } = await fixture();
  // The development configuration's own proxy, pointed at this server.
  const vite = await createViteServer({
    configFile: false,
    logLevel: 'silent',
    server: { host: '127.0.0.1', port: 0, watch: null, proxy: { '/api': { ...modellingServerProxy, target: origin } } },
  });
  try {
    await vite.listen();
    const viteOrigin = `http://127.0.0.1:${(vite.httpServer!.address() as AddressInfo).port}`;
    const answer = await (await commandFromPage(viteOrigin, viteOrigin, 5)).json();
    assert.equal(answer.id, 5);
    assert.equal((await commandFromPage(viteOrigin, 'http://elsewhere.invalid', 6)).status, 403);
  } finally {
    await vite.close();
    await server.close();
    await rm(directory, { recursive: true, force: true });
  }
});
