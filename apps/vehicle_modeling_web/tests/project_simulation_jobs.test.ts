import assert from 'node:assert/strict';
import { on, once } from 'node:events';
import { existsSync } from 'node:fs';
import { mkdir, mkdtemp, readFile, readdir, rm, writeFile } from 'node:fs/promises';
import { createServer, type AddressInfo, type Socket } from 'node:net';
import { tmpdir } from 'node:os';
import { basename, dirname, join } from 'node:path';
import { createInterface } from 'node:readline';
import { test, type TestContext } from 'node:test';

import { startVehicleModelingHttpServer } from '../server/vehicle_modeling_http_server.ts';

async function jobServer(t: TestContext, customRoot = false) {
  const directory = await mkdtemp(join(tmpdir(), 'orvd-job-tests-'));
  const program = join(directory, 'controlled-child');
  const source = await readFile(new URL('./fixtures/controlled_project_job.cjs', import.meta.url), 'utf8');
  await writeFile(program, `#!${process.execPath}\n${source}`, { mode: 0o755 });
  const control = createServer();
  const connections = on(control, 'connection');
  await new Promise<void>((done) => control.listen(0, '127.0.0.1', done));
  await writeFile(join(directory, 'control-port'), String((control.address() as AddressInfo).port));
  const projects = join(directory, 'projects');
  await mkdir(projects);
  const resultsRoot = customRoot ? join(directory, 'other results') : undefined;
  const options = {
    servicePath: program, jobCommand: program, resultsRoot, vehicleProjectsDirectory: projects,
    dataRoot: directory,
    startingPoints: [], staticDirectory: directory, host: '127.0.0.1', port: 0, terminal: null,
  };
  const server = await startVehicleModelingHttpServer(options, (reason) => assert.fail(reason));
  t.after(async () => {
    await server.close();
    await connections.return?.();
    await new Promise<void>((done) => control.close(() => done()));
    await rm(directory, { recursive: true, force: true });
  });
  const command = async (command: string, fields: Record<string, unknown> = {}) => {
    const response = await fetch(`http://127.0.0.1:${server.port}/api/command`, {
      method: 'POST', headers: { Connection: 'close' }, body: JSON.stringify({ command, ...fields }),
    });
    assert.equal(response.status, 200);
    return response.json();
  };
  const worker = async () => {
    const [socket] = (await connections.next()).value as [Socket];
    const lines = createInterface({ input: socket })[Symbol.asyncIterator]();
    const ready: { file: string; output: string; partial: string } = JSON.parse((await lines.next()).value!);
    return {
      ...ready, closed: once(socket, 'close'),
      async instruct(instruction: string) {
        socket.write(instruction + '\n');
        assert.deepEqual(await lines.next(), { value: instruction, done: false });
      },
      exit(instruction: string) { socket.write(instruction + '\n'); },
    };
  };
  return { command, worker, projects, resultsRoot };
}

test('a frozen job survives edits, undo, Save As and new HTTP requests; publication wins a later cancellation', { timeout: 20000 }, async (t) => {
  const { command, worker, projects } = await jobServer(t);
  assert.equal((await command('get_job')).result.job, null);
  const starts = await Promise.all([command('start_job'), command('start_job')]);
  assert.equal(starts.filter((answer) => answer.ok).length, 1);
  assert.match(starts.find((answer) => !answer.ok).error.message, /a computation is already in progress/);
  const job = starts.find((answer) => answer.ok).result.job;
  const child = await worker();
  assert.equal(job.result_directory, null);
  assert.equal(dirname(child.output), join(projects, 'simulation_results', 'Specimen'));
  assert.match(basename(child.output), /^\d{4}-\d\d-\d\dT\d\d-\d\d-\d\d\.\d{3}Z-1$/);
  assert.equal(job.project_name, 'Specimen');
  assert.equal(job.current_project, true);
  assert.equal((await command('cancel_job', { job_id: job.job_id + 1 })).ok, false);
  await child.instruct('advance');
  await t.waitFor(async () => {
    const current = (await command('get_job')).result.job;
    assert.deepEqual([current.job_id, current.status, current.phase, current.time_seconds, current.end_time_seconds],
      [job.job_id, 'running', 'advance', 0.375, 1]);
  }, { timeout: 10000 });
  for (const edit of [{ command: 'set_property', value: 2 }, { command: 'undo' }, { command: 'set_property', value: 3 },
    { command: 'save_vehicle_project_as', name: 'Renamed', directory: join(projects, 'elsewhere') }]) {
    assert.equal((await command(edit.command, edit)).ok, true);
  }
  await child.instruct('publish');
  const ended = (await command('cancel_job', { job_id: job.job_id })).result.job;
  assert.equal(ended.result_directory, child.output);
  assert.equal(ended.reason, null);
  assert.deepEqual([ended.status, ended.failure_record], ['completed', null]);
  assert.equal(ended.current_project, true);
  assert.ok(!Object.hasOwn(ended, 'project_revision'));
  assert.deepEqual((await command('get_job')).result.job, ended);
  assert.equal((await command('clear_job', { job_id: job.job_id })).result.job, null);
  assert.equal((await command('get_job')).result.job, null);
  assert.deepEqual(JSON.parse(await readFile(join(ended.result_directory, 'observed.json'), 'utf8')), { name: 'Specimen', sample: 1 });
  assert.equal(existsSync(dirname(child.file)), false);
  assert.deepEqual(await readdir(dirname(ended.result_directory)), [basename(ended.result_directory)]);

  const next = (await command('start_job')).result.job;
  assert.equal(next.result_directory, null);
  assert.equal(next.project_name, 'Renamed');
  const second = await worker();
  assert.equal((await command('open_vehicle_project')).ok, false);
  assert.equal((await command('get_job')).result.job.current_project, true);
  await command('open_vehicle_project', { name: 'Renamed' });
  assert.equal((await command('get_job')).result.job.current_project, false);
  assert.equal((await command('cancel_job', { job_id: next.job_id })).result.job.status, 'cancelled');
  assert.equal(existsSync(dirname(second.file)), false);
  assert.equal(dirname(second.output), join(projects, 'elsewhere', 'simulation_results', 'Renamed'));
  assert.equal(existsSync(second.output), false);
});

test('a refusal keeps its location and a pre-existing result belongs to the earlier job', async (t) => {
  const { command, resultsRoot } = await jobServer(t, true);
  await command('set_property', { value: -1 });
  assert.deepEqual(await command('start_job', { id: 17 }), { id: 17, ok: false, error: {
    subject: { settings: 'input' }, property: 'value', message: 'negative value',
  } });
  assert.equal((await command('get_job')).result.job, null);
  assert.equal(existsSync(resultsRoot!), false);
  await command('undo');
  t.mock.method(Date.prototype, 'toISOString', () => '2025-01-02T03:04:05.000Z');
  const directory = join(resultsRoot!, 'Specimen', '2025-01-02T03-04-05.000Z-1');
  await mkdir(directory, { recursive: true });
  await writeFile(join(directory, 'other-result'), 'prior contents');
  await command('start_job');
  await t.waitFor(async () => {
    const job = (await command('get_job')).result.job;
    assert.deepEqual([job.status, job.result_directory, job.reason], ['failed', null, 'output already exists']);
  });
  assert.equal(await readFile(join(directory, 'other-result'), 'utf8'), 'prior contents');
  for (const name of ['.', '..']) {
    await command('save_vehicle_project_as', { name, directory: resultsRoot });
    assert.match((await command('start_job')).error.message, /cannot name a result subdirectory/);
  }
});

test('cancel on either side of the atomic rename leaves one outcome and allows an immediate restart', async (t) => {
  const { command, worker } = await jobServer(t);
  for (const published of [false, true]) {
    const { job } = (await command('start_job')).result;
    const child = await worker();
    await child.instruct(published ? 'publish-before-report' : 'publication');
    const ended = (await command('cancel_job', { job_id: job.job_id })).result.job;
    assert.equal(ended.status, published ? 'completed' : 'cancelled');
    assert.equal(ended.result_directory, published ? child.output : null);
    assert.equal(ended.reason, null);
    assert.equal(existsSync(child.output), published);
    assert.equal(existsSync(child.partial), false);
    assert.equal(existsSync(dirname(child.file)), false);
    if (published) assert.equal(JSON.parse(await readFile(join(child.output, 'observed.json'), 'utf8')).sample, 1);
    assert.deepEqual((await command('get_job')).result.job, ended);
    assert.deepEqual((await command('cancel_job', { job_id: job.job_id })).result.job, ended);
  }
});

test('a run that its constraints stopped is completed with what it reached, and says why', async (t) => {
  const { command, worker } = await jobServer(t);
  const { job } = (await command('start_job')).result;
  const child = await worker();
  await child.instruct('publish-stopped');
  const ended = (await command('cancel_job', { job_id: job.job_id })).result.job;
  assert.deepEqual([ended.status, ended.result_directory, ended.failure_record, ended.reason],
    ['completed', child.output, null, 'stopped near a singular position']);
  const { results: [run] } = (await command('list_results')).result;
  assert.deepEqual([run.status, run.time_seconds, run.end_time_seconds, run.reason],
    ['stopped_by_constraints', 0.565, 1, ended.reason]);
});

test('a native failure keeps its archive; an unreported exit uses the last diagnostic', async (t) => {
  const { command, worker } = await jobServer(t);
  for (const instruction of ['fail', 'crash']) {
    const { job } = (await command('start_job')).result;
    const child = await worker();
    child.exit(instruction);
    await child.closed;
    const failed = await t.waitFor(async () => {
      const latest = (await command('get_job')).result.job;
      assert.equal(latest.status, 'failed');
      return latest;
    });
    assert.deepEqual((await command('cancel_job', { job_id: job.job_id })).result.job, failed);
    assert.equal(failed.result_directory, null);
    if (instruction === 'fail') {
      assert.equal(JSON.parse(await readFile(failed.failure_record, 'utf8')).extra, 'native diagnostic only');
      assert.equal(failed.reason, 'step budget exhausted');
      assert.deepEqual(await readdir(dirname(child.output)), [basename(child.output) + '.failed']);
      assert.equal(failed.failure_record, join(child.output + '.failed', basename(child.output) + '.failure_result.json'));
    } else {
      assert.equal(failed.failure_record, null);
      assert.equal(failed.reason, 'last worker diagnostic');
    }
    const { results } = (await command('list_results')).result;
    assert.equal(results.length, 1, 'an exit without an archive adds no record');
    assert.deepEqual([results[0].status, results[0].failure_stage, results[0].time_seconds], ['failed', 'advance', 0.4375]);
    assert.equal(existsSync(child.partial), false);
    assert.equal(existsSync(dirname(child.file)), false);
  }
});
