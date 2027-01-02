import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { SendCommand } from '../src/service/modeling_server_command_channel.ts';
import type { ServiceAnswer } from '../src/service/vehicle_modeling_service_protocol.ts';
import { ResultCurvesSession, type ResultChannel } from '../src/session/result_curves_session.ts';

const run = { project_name: 'Example', status: 'completed', started_at: '2026-12-04T06:24:00.179Z',
  finished_at: '2026-12-04T06:24:01.179Z', time_seconds: 6, end_time_seconds: 6, failure_stage: null, reason: null };
const location = { ...run, result_directory: '/runs/Example/run', failure_record: null };
const bounds = { start_time_nanoseconds: 1_000_000_000, terminal_time_nanoseconds: 6_000_000_000, tables: ['samples', 'patches'], has_scene: false };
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
      case 'list_results': return accepted({ root: '/runs', folder: 'projects', folders: [], results: [location] });
      case 'open_result': return accepted({ ...bounds, directory: fields.result_directory, run });
      case 'list_channels': return accepted({ channels: fields.table === 'samples' ? channels : [{ ...channels[1], patch_ordinal: 0 }] });
      case 'read_sample':
        return accepted({ time_nanoseconds: fields.time_nanoseconds, values: fields.channel_indices });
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
  await Promise.all([session.list('projects'), session.open(location.result_directory)]);
  assert.deepEqual(session.state.results, [location]);
  assert.equal(session.state.root, '/runs');
  assert.deepEqual(session.state.run, run);
  assert.deepEqual(session.state.extent, [1, 6]);
  assert.deepEqual([...session.state.tables.keys()], bounds.tables);
  assert.deepEqual(session.state.selected, []);
  assert.ok(!requests.some(r => r.command === 'list_channels'));
  assert.deepEqual(requests[0]!.fields, { folder: 'projects' });
  await session.open('/moved example');
  assert.equal(session.state.directory, '/moved example');
  await session.loadChannels('patches');
  await session.loadChannels('patches');
  assert.equal(requests.filter(r => r.command === 'list_channels').length, 1);
  assert.equal(session.state.tables.get('patches')!.channels!.data![0]!.patch_ordinal, 0);
  assert.deepEqual(requests.at(-1)!.fields, { result_directory: '/moved example', table: 'patches' });
  assert.equal(requests.some(({ command }) => command === 'read_curves'), false);
  assert.equal(session.state.hasScene, false);
});

function playbackReader() {
  const { send: curves } = reader();
  const calls: string[] = [];
  const ticks = [...Array.from({ length: 41 }, (_, i) => i * 20_000_000), 805_000_000];
  const recorded = ticks.map((time, index) => ({ sample_index: index, time_nanoseconds: time,
    time_seconds: time / 1e9, bodies: [{ position_meters: [index, 0, 0] }], wheel_spin_angles_radians: [index * 7.3] }));
  const send: SendCommand = async (command, fields = {}) => {
    calls.push(command);
    if (command === 'open_result') return accepted({ ...bounds, directory: fields.result_directory, run: null, start_time_nanoseconds: 0,
      terminal_time_nanoseconds: ticks.at(-1), has_scene: fields.result_directory !== 'tables' });
    if (command === 'read_scene') return accepted({ description: { nominal_sample_period_seconds: 0.02 }, frame_count: ticks.length });
    if (command === 'read_scene_frames') {
      const start = fields.start_nanoseconds as number;
      const end = fields.end_nanoseconds as number;
      const first = ticks.filter(tick => tick <= start).length - 1;
      return accepted({ frames: recorded.slice(first, ticks.filter(tick => tick <= end).length) });
    }
    return curves(command, fields);
  };
  return { send, calls, recorded };
}

test('playback holds the recorded pose, changes speed, crosses blocks and stops at the shared window end', async () => {
  const { send, calls, recorded } = playbackReader();
  const session = new ResultCurvesSession(send);
  await session.open('run');
  await session.loadChannels('samples');
  await session.setPixelWidth(200);
  await session.toggleChannel('samples', 0);
  const reads = () => calls.filter(c => c === 'read_scene_frames').length;
  assert.equal(reads(), 1);
  assert.equal(session.state.frame, recorded[0]);
  await session.play();
  await session.advancePlayback(0.015);
  assert.equal(session.state.cursor, 0.015);
  assert.equal(session.state.frame, recorded[0], 'the complete pose and wheel angle stay at the preceding frame');
  session.setSpeed(2);
  await session.advancePlayback(0.0125);
  assert.equal(session.state.frame, recorded[2], 'the exact boundary belongs to the new frame');
  session.pause();
  await session.advancePlayback(1);
  assert.equal(session.state.cursor, 0.04);
  await session.setCursor(0.64);
  assert.equal(reads(), 1, 'the right endpoint is already in the loaded block');
  await session.play();
  await session.advancePlayback(0.0075);
  assert.equal(reads(), 2);
  assert.equal(session.state.cursor, 0.655);
  assert.equal(session.state.frame, recorded[32]);
  await session.setCursor(0.785);
  assert.equal(session.state.playing, false);
  await session.play();
  await session.advancePlayback(0.1);
  assert.deepEqual([session.state.playing, session.state.cursor, session.state.frame], [false, 0.805, recorded.at(-1)]);
  assert.equal(calls.filter(c => c === 'read_curves').length, 1, 'playback and seeking never reread a curve');
  assert.equal(calls.filter(c => c === 'read_scene').length, 1);
  await session.setWindow([0.2, 0.231]);
  await session.play();
  assert.equal(session.state.cursor, 0.2, 'playing from the end restarts at the window start');
  await session.advancePlayback(1);
  assert.deepEqual([session.state.playing, session.state.cursor, session.state.frame], [false, 0.231, recorded[11]]);
});

test('the displayed frame holds while the next block loads and late frames cannot overwrite another result', async () => {
  const { send, recorded } = playbackReader();
  let finish!: () => void;
  let held = 0;
  const session = new ResultCurvesSession((command, fields) => {
    const answer = send(command, fields);
    if (command === 'read_scene_frames' && fields!.start_nanoseconds !== 0) {
      ++held;
      return new Promise(resolve => { finish = () => resolve(answer); });
    }
    return answer;
  });
  await session.open('run');
  await session.setCursor(0.64);
  await session.play();
  const first = session.advancePlayback(0.06);
  assert.equal(session.state.frame, recorded[32]);
  await session.advancePlayback(0.01);
  assert.equal(session.state.cursor, 0.7, 'playback waits for the requested block');
  await session.setCursor(0.785);
  assert.equal(held, 1);
  assert.equal(session.state.frame, recorded[32], 'seeking inside the pending block keeps the last displayed pose and time');
  finish();
  await first;
  assert.equal(session.state.frame, recorded[39]);
  await session.setCursor(0.1);
  const late = session.setCursor(0.7);
  await session.open('tables');
  finish();
  await late;
  assert.deepEqual([session.state.hasScene, session.state.frame, session.state.scene], [false, null, null]);
});

test('selected quantities share a window and cursor; moving the cursor reads one row without rereading curves', async () => {
  const { send, requests } = reader();
  const session = new ResultCurvesSession(send);
  await session.open(location.result_directory);
  await session.loadChannels('samples');
  await session.toggleChannel('samples', 2);
  const curveReads = () => requests.filter(({ command }) => command === 'read_curves');
  assert.equal(curveReads().length, 0, 'wait for plot width');
  await session.setPixelWidth(320);
  await session.toggleChannel('samples', 1);
  await session.setWindow([2.001, 4.2]);
  assert.deepEqual(curveReads().at(-1)!.fields, {
    result_directory: location.result_directory, table: 'samples', channel_indices: [2, 1], pixel_width: 320,
    start_nanoseconds: 2_001_000_000, end_nanoseconds: 4_200_000_000,
  });
  const table = () => session.state.tables.get('samples')!;
  assert.deepEqual(table().curves!.data!.get(2), [[[2.001, 2]], [[4.2, 4]]], 'preserve gaps and original sample times');
  assert.deepEqual(table().curves!.data!.get(1), [[[2.001, 1]], [[4.2, 2]]]);
  assert.equal(session.state.cursor, 2.001);
  const beforeCursor = curveReads().length;
  await session.setCursor(3.1);
  assert.equal(session.state.cursor, 3.1);
  assert.equal(curveReads().length, beforeCursor);
  assert.deepEqual(requests.at(-1), { command: 'read_sample', fields: {
    result_directory: location.result_directory, table: 'samples', channel_indices: [2, 1], time_nanoseconds: 3_100_000_000,
  } });
  assert.deepEqual(table().sample?.data, { time: 3_100_000_000, values: new Map([[2, 2], [1, 1]]) });
  await session.resetWindow();
  assert.deepEqual(session.state.window, [1, 6]);
  assert.equal(session.state.cursor, 3.1);
  await session.toggleChannel('samples', 2);
  assert.deepEqual([...table().curves!.data!.keys()], [1]);
  session.clearSelection();
  assert.deepEqual(session.state.selected, []);
  assert.equal(table().curves, undefined);
});

test('a pending cursor read skips intermediate positions and cannot overwrite a new selection', async () => {
  const { send, requests } = reader();
  let release!: (answer: ServiceAnswer) => void;
  let hold = false;
  const session = new ResultCurvesSession((command, fields) => {
    const answer = send(command, fields);
    if (hold && command === 'read_sample') return new Promise(resolve => { release = resolve; });
    return answer;
  });
  await session.open(location.result_directory);
  await session.loadChannels('samples');
  await session.toggleChannel('samples', 1);
  const publishedTimes: (number | null)[] = [];
  const sample = () => session.state.tables.get('samples')?.sample?.data;
  const unsubscribe = session.subscribe(() => {
    const row = sample();
    if (row) publishedTimes.push(row.time);
  });
  hold = true;
  const first = session.setCursor(2);
  const skipped = session.setCursor(3);
  const last = session.setCursor(4);
  const selection = session.toggleChannel('samples', 2);
  const ticks = () => requests.filter(({ command }) => command === 'read_sample').map(({ fields }) => fields.time_nanoseconds);
  assert.deepEqual(ticks(), [1e9, 2e9]);
  assert.equal(sample(), undefined);
  hold = false;
  release(accepted({ time_nanoseconds: 2e9, values: [900] }));
  await Promise.all([first, skipped, last, selection]);
  unsubscribe();
  assert.deepEqual(ticks(), [1e9, 2e9, 4e9]);
  assert.deepEqual(publishedTimes, [4e9]);
  assert.deepEqual(sample(), { time: 4e9, values: new Map([[1, 1], [2, 2]]) });

  hold = true;
  const late = session.setCursor(5);
  session.clearSelection();
  release({ ok: false, refusal: { subject: null, property: null, message: 'late refusal', messageZh: null } });
  await late;
  assert.equal(sample(), undefined);
  assert.equal(session.state.tables.get('samples')!.sample, undefined);
});

test('late curve and catalogue replies cannot replace the latest directory, selection or error', async () => {
  const { send } = reader();
  let finishOpening!: (value: ServiceAnswer) => void;
  let finishSampling!: (value: ServiceAnswer) => void;
  const session = new ResultCurvesSession((command, fields) => {
    if (command === 'open_result' && fields?.result_directory === 'first') return new Promise(resolve => { finishOpening = resolve; });
    if (command === 'read_curves') return new Promise(resolve => { finishSampling = resolve; });
    if (command === 'open_result' && fields?.result_directory === 'missing')
      return Promise.resolve({ ok: false, refusal: { subject: null, property: null, message: 'missing result', messageZh: null } });
    return send(command, fields);
  });
  const first = session.open('first');
  await session.open('second');
  finishOpening(accepted({ ...bounds, tables: [] }));
  await first;
  assert.deepEqual([...session.state.tables.keys()], bounds.tables);
  await session.loadChannels('samples');
  await session.setPixelWidth(640);
  const sampling = session.toggleChannel('samples', 0);
  await session.open('missing');
  finishSampling(accepted({ curves: [{ segments: [[[0, 0]]] }] }));
  await sampling;
  assert.equal(session.state.error, 'missing result');
  assert.equal(session.state.directory, 'missing');
  assert.equal(session.state.tables.size, 0);
  assert.deepEqual(session.state.selected, []);
});

test('interleaved objects and tables share the clock and keep their own column indices', async () => {
  const { send, requests } = reader();
  const session = new ResultCurvesSession(send);
  await session.open('run');
  await session.setPixelWidth(480);
  await Promise.all(bounds.tables.map(table => session.loadChannels(table)));
  await session.toggleChannel('samples', 2);
  await session.toggleChannel('patches', 0);
  requests.length = 0;
  await session.toggleChannel('samples', 0);
  assert.deepEqual(requests.map(r => r.fields.table), ['samples', 'samples']);
  assert.deepEqual(session.state.selected.map(c => [c.table, c.index, c.object]),
    [['samples', 2, 'B'], ['patches', 0, 'B'], ['samples', 0, 'A']]);
  for (const update of [() => session.setPixelWidth(510), () => session.setWindow([1, 5]), () => session.setCursor(3)]) {
    requests.length = 0;
    await update();
    assert.deepEqual(requests.map(r => [r.fields.table, r.fields.channel_indices]), [['samples', [2, 0]], ['patches', [0]]]);
  }
  assert.ok(requests.every(r => r.command === 'read_sample'));
  await session.toggleChannel('samples', 2);
  await session.toggleChannel('samples', 2);
  assert.deepEqual(session.state.selected.map(c => c.index), [0, 0, 2]);
});

test('a failed table can retry independently and replies cannot cross requests or openings', async () => {
  const { send, requests } = reader();
  const pending: ((answer: ServiceAnswer) => void)[] = [];
  const session = new ResultCurvesSession((command, fields) => {
    if (fields?.table === 'patches') return new Promise(resolve => pending.push(resolve));
    return send(command, fields);
  });
  const refused: ServiceAnswer = { ok: false, refusal: { subject: null, property: null, message: 'unreadable', messageZh: null } };
  const patches = () => session.state.tables.get('patches')!;
  await session.open('run');
  await session.setPixelWidth(250);
  const initial = session.loadChannels('patches');
  await session.loadChannels('samples');
  await session.toggleChannel('samples', 0);
  pending.shift()!(refused);
  await initial;
  assert.equal(patches().channels?.error, 'unreadable');
  const reload = session.retry('patches');
  pending.shift()!(accepted({ channels: [channels[1]] }));
  await reload;
  const other = session.state.tables.get('samples');
  const choose = session.toggleChannel('patches', 0);
  pending.pop()!(accepted({ time_nanoseconds: 1e9, values: [null] }));
  pending.shift()!(refused);
  await choose;
  assert.equal(patches().curves?.error, 'unreadable');
  assert.equal(patches().sample?.data?.values.get(0), null);
  assert.equal(session.state.tables.get('samples'), other);
  const retry = session.retry('patches');
  assert.equal(pending.length, 1);
  const zoom = session.setWindow([1, 2]);
  pending.pop()!(accepted({ curves: [{ segments: [[[2e9, 7]]] }] }));
  await zoom;
  pending.shift()!(refused);
  await retry;
  assert.deepEqual(patches().curves?.data?.get(0), [[[2, 7]]]);
  assert.equal(session.state.tables.get('samples')!.sample!.data!.values.get(0), 0);
  const jump = session.setCursor(2);
  pending.shift()!(refused);
  await jump;
  assert.equal(patches().sample?.error, 'unreadable');
  const count = requests.length;
  const refresh = session.retry('patches');
  assert.equal(pending.length, 1);
  pending.shift()!(accepted({ time_nanoseconds: 2e9, values: [8] }));
  await refresh;
  assert.equal(patches().sample?.data?.values.get(0), 8);
  assert.equal(requests.length, count);
  const late = session.setWindow([1, 3]);
  await session.toggleChannel('patches', 0);
  pending.shift()!(accepted({ curves: [{ segments: [] }] }));
  await late;
  assert.equal(patches().curves, undefined);
  await session.open('run');
  const old = session.loadChannels('patches');
  await session.open('run');
  pending.shift()!(accepted({ channels }));
  await old;
  assert.equal(patches().channels, undefined);
});
