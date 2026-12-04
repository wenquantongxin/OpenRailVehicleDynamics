import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { SendCommand } from '../src/service/modeling_server_command_channel.ts';
import type { ServiceAnswer } from '../src/service/vehicle_modeling_service_protocol.ts';
import { ResultCurvesSession, type ResultChannel } from '../src/session/result_curves_session.ts';

const location = { project_name: 'Example', result_directory: '/runs/Example/run' };
const bounds = { start_time_nanoseconds: 1_000_000_000, terminal_time_nanoseconds: 6_000_000_000, tables: ['samples', 'patches'] };
const channels: ResultChannel[] = [
  { object: 'A', quantity: 'value', unit: 'm', reference_frame: 'world', column_name: 'A.value', patch_ordinal: null },
  { object: 'B', quantity: 'value', unit: 'm', reference_frame: 'world', column_name: 'B.value', patch_ordinal: null },
  { object: 'B', quantity: 'angle', title: { en: 'Angle', zh: '角度' }, unit: 'rad', reference_frame: '', column_name: 'B.angle', patch_ordinal: null },
];
const accepted = (result: unknown): ServiceAnswer => ({ ok: true, session: null, result });

function reader() {
  const requests: { command: string; fields: Readonly<Record<string, unknown>> }[] = [];
  const send: SendCommand = async (command, fields = {}) => {
    requests.push({ command, fields });
    switch (command) {
      case 'list_results': return accepted({ results: [location] });
      case 'open_result': return accepted(bounds);
      case 'list_channels': return accepted({ channels: fields.table === 'samples' ? channels : [{ ...channels[1], patch_ordinal: 0 }] });
      case 'read_curves':
        return accepted({ curves: (fields.channel_indices as number[]).map(index => ({
          segments: [[[fields.start_nanoseconds, index]], [[fields.end_nanoseconds, 2 * index]]],
        })) });
      default: throw new Error(command);
    }
  };
  return { requests, send };
}

test('completed, listed and moved result directories open through the same channel catalogue', async () => {
  const { send, requests } = reader();
  const session = new ResultCurvesSession(send);
  await Promise.all([session.list('/projects'), session.open(location.result_directory)]);
  assert.deepEqual(session.state.results, [location]);
  assert.deepEqual(session.state.extent, [1, 6]);
  assert.deepEqual([session.state.table, session.state.object, session.state.selected], ['samples', 'A', []]);
  assert.deepEqual(requests[0]!.fields, { project_directory: '/projects' });
  await session.open('/moved example');
  assert.equal(session.state.directory, '/moved example');
  await session.selectTable('patches');
  assert.equal(session.state.channels[0]!.patch_ordinal, 0);
  assert.deepEqual(requests.at(-1)!.fields, { result_directory: '/moved example', table: 'patches' });
  assert.equal(requests.some(({ command }) => command === 'read_curves'), false);
});

test('selected quantities share a window, read by actual width; the shared cursor moves without another read', async () => {
  const { send, requests } = reader();
  const session = new ResultCurvesSession(send);
  await session.open(location.result_directory);
  session.selectObject('B');
  await session.toggleChannel(2);
  assert.equal(requests.at(-1)!.command, 'list_channels', 'wait for plot width');
  await session.setPixelWidth(320);
  await session.toggleChannel(1);
  await session.setWindow([2.001, 4.2]);
  assert.deepEqual(requests.at(-1)!.fields, {
    result_directory: location.result_directory, table: 'samples', channel_indices: [2, 1], pixel_width: 320,
    start_nanoseconds: 2_001_000_000, end_nanoseconds: 4_200_000_000,
  });
  assert.deepEqual(session.state.curves.get(2), [[[2.001, 2]], [[4.2, 4]]], 'preserve gaps and original sample times');
  assert.deepEqual(session.state.curves.get(1), [[[2.001, 1]], [[4.2, 2]]]);
  assert.equal(session.state.cursor, 2.001);
  const beforeCursor = requests.length;
  session.setCursor(3.1);
  assert.equal(session.state.cursor, 3.1);
  assert.equal(requests.length, beforeCursor);
  await session.resetWindow();
  assert.deepEqual(session.state.window, [1, 6]);
  assert.equal(session.state.cursor, 3.1);
  await session.toggleChannel(2);
  assert.deepEqual([...session.state.curves.keys()], [1]);
  session.selectObject('A');
  assert.deepEqual(session.state.selected, []);
  assert.equal(session.state.curves.size, 0);
});

test('late curve and catalogue replies cannot replace the latest directory, selection or error', async () => {
  const { send } = reader();
  let finishOpening!: (value: ServiceAnswer) => void;
  let finishSampling!: (value: ServiceAnswer) => void;
  const session = new ResultCurvesSession((command, fields) => {
    if (command === 'open_result' && fields?.result_directory === 'first') return new Promise(resolve => { finishOpening = resolve; });
    if (command === 'read_curves') return new Promise(resolve => { finishSampling = resolve; });
    if (command === 'open_result' && fields?.result_directory === 'missing')
      return Promise.resolve({ ok: false, refusal: { subject: null, property: null, message: 'missing result' } });
    return send(command, fields);
  });
  const first = session.open('first');
  await session.open('second');
  finishOpening(accepted({ ...bounds, tables: [] }));
  await first;
  assert.deepEqual(session.state.tables, bounds.tables);
  await session.setPixelWidth(640);
  const sampling = session.toggleChannel(0);
  await session.open('missing');
  finishSampling(accepted({ curves: [{ segments: [[[0, 0]]] }] }));
  await sampling;
  assert.equal(session.state.error, 'missing result');
  assert.equal(session.state.directory, 'missing');
  assert.equal(session.state.curves.size, 0);
  assert.deepEqual(session.state.selected, []);
});
