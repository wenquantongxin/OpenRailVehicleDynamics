import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, mkdtempSync } from 'node:fs';
import { rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import { createInterface } from 'node:readline';

import type { ProjectJob, RunSelection } from '../src/service/project_job.ts';
import type { JsonLineCommandProcess } from './json_line_command_process.ts';
import { browse, deleteProject, managedDirectory, openProjectFile, projectList, relativeFolder } from './project_files.ts';
import { deleteResults, jobOutput, listProjectResults, registerRun, runSize } from './project_result_directories.ts';

export interface ProjectJobOptions {
  vehicleProjectsDirectory: string;
  jobCommand?: string;
}

interface Request {
  command?: string;
  id?: unknown;
  job_id?: unknown;
  folder?: string;
  name?: string;
  items?: RunSelection[];
}

function serverAnswer(id: unknown, result: unknown): string {
  return JSON.stringify({ id, ok: true, revision: null, can_undo: null, can_redo: null, has_unsaved_changes: null, result });
}

function jobRefusal(id: unknown, message: string): string {
  return JSON.stringify({ id, ok: false, error: { subject: null, property: null, message, message_zh: null } });
}

const removeTree = (path: string) => rm(path, { recursive: true, force: true }).catch(console.error);

function runFrozenProject(project: symbol, report: Omit<ProjectJob, 'current_project'>, command: string,
  file: string, dataRoot: string, snapshot: string, output: string, source: string | null) {
  const child = spawn(command, [file, '--data-root', dataRoot, '--output', output], { stdio: ['ignore', 'pipe', 'pipe'] });
  const progress = createInterface({ input: child.stdout });
  let workingDirectories: string[] = [];
  let failure: { failure_record: string | null; reason: string } | undefined;
  let stopped: string | null = null;
  let diagnostic = '';
  child.once('error', (error) => { diagnostic = error.message; });
  createInterface({ input: child.stderr }).on('line', (line) => { diagnostic = line; });
  progress.on('line', (line) => {
    const event = JSON.parse(line);
    if (event.phase === 'failed') {
      failure = event;
      return;
    }
    report.phase = event.phase;
    stopped = event.stopped_by_constraints ?? stopped;
    if (event.phase === 'check') workingDirectories = event.working_directories;
    report.time_seconds = event.accepted_time_seconds ?? report.time_seconds;
    report.end_time_seconds ??= event.terminal_time_seconds ?? null;
  });

  const closed = new Promise<[number | null, NodeJS.Signals | null]>((resolve) => {
    child.once('close', (code, signal) => resolve([code, signal]));
  });
  // Even an immediate cancel must let the worker name its scratch directories before terminating it.
  const ready = Promise.race([once(progress, 'line'), closed]);
  const finished = closed.then(async ([code, signal]) => {
    let outcome: Partial<ProjectJob>;
    if (failure) {
      outcome = { status: 'failed', failure_record: failure.failure_record, reason: failure.reason };
    } else if (workingDirectories.length && existsSync(join(output, 'COMPLETE'))) {
      // The rename can finish before the worker writes its terminal line. A run that its
      // constraints stopped has its results up to there, and says why.
      outcome = { status: 'completed', phase: 'complete', result_directory: output, reason: stopped };
    } else if (child.killed && signal === 'SIGKILL') {
      outcome = { status: 'cancelled' };
    } else {
      outcome = { status: 'failed', reason: diagnostic || (signal ? `job command ended by ${signal}` : `job command exited with code ${code}`) };
    }
    const ended = { ...report, ...outcome };
    try {
      await registerRun(output, ended);
    } catch (error) {
      ended.registration_error = error instanceof Error ? error.message : String(error);
    }
    await Promise.all([snapshot, ...workingDirectories].map(removeTree));
    Object.assign(report, ended);
  });
  return {
    project, report, output, source,
    async cancel() {
      await ready;
      if (workingDirectories.length && report.status === 'running' && !child.killed) child.kill('SIGKILL');
      await finished;
    },
  };
}

/** One active job per server, and the last outcome across HTTP connections. */
export class ProjectSimulationJobs {
  private sequence = 0;
  private project = Symbol();
  private starting: Promise<string> | null = null;
  private latest: ReturnType<typeof runFrozenProject> | null = null;
  private readonly options: ProjectJobOptions;
  private readonly service: JsonLineCommandProcess;
  private readonly releaseResult: (path: string) => Promise<void>;

  constructor(options: ProjectJobOptions, service: JsonLineCommandProcess, releaseResult: (path: string) => Promise<void>) {
    this.releaseResult = releaseResult;
    this.options = options;
    this.service = service;
  }

  private answer(id: unknown, job = this.latest) {
    return serverAnswer(id, { job: job && { ...job.report, current_project: job.project === this.project } });
  }

  private async start(id: unknown): Promise<string> {
    const snapshot = mkdtempSync(join(tmpdir(), 'orvd-project-job-'));
    const dataRoot = join(snapshot, 'project');
    try {
      const line = await this.service.exchange(JSON.stringify({ command: 'freeze_project', id, directory: dataRoot }));
      const frozen = JSON.parse(line);
      if (!frozen.ok) {
        await removeTree(snapshot);
        return line;
      }
      // Capture ownership in the service's reply order, before any directory I/O.
      const project = this.project;
      const { name, file, source_file } = frozen.result;
      const started = new Date().toISOString();
      const output = await jobOutput(this.options.vehicleProjectsDirectory, source_file, name, started);
      this.latest = runFrozenProject(project, {
        job_id: ++this.sequence, project_name: name, started_at: started, registration_error: null,
        status: 'running', phase: null, time_seconds: null, end_time_seconds: null,
        result_directory: null, failure_record: null, reason: null,
      }, this.options.jobCommand ?? 'orvd_simulate_project', file, dataRoot, snapshot, output, source_file);
      return this.answer(id);
    } catch (error) {
      await removeTree(snapshot);
      throw error;
    }
  }

  private async files({ command, id = null, folder, name, items }: Request): Promise<string> {
    const base = this.options.vehicleProjectsDirectory;
    const active = this.latest?.report.status === 'running' ? this.latest : null;
    if (command === 'list_vehicle_projects') {
      return JSON.stringify(await projectList(this.service, base, folder!, id));
    }
    if (command === 'delete_project') {
      await deleteProject(this.service, base, folder!, name!, active?.source ?? null);
      return serverAnswer(id, {});
    }
    if (command === 'delete_results') {
      const root = await managedDirectory(base, folder!);
      const outcomes = await deleteResults(root, items!, active?.output ?? null, this.releaseResult);
      if (outcomes.some(item => !item.error && item.path === this.latest?.output)) this.latest = null;
      return serverAnswer(id, { outcomes });
    }
    // Omitting the folder means the open document's own directory, including an external one.
    const source = folder === undefined ? await openProjectFile(this.service) : null;
    const current = source ? dirname(source) : base;
    const selected = folder ?? relativeFolder(base, current);
    const directory = selected === null ? current : await managedDirectory(base, selected);
    if (command === 'run_size') return serverAnswer(id, { bytes: await runSize(directory, name!) });
    const { location, entries } = await browse(directory, selected);
    return serverAnswer(id, { ...location, results: await listProjectResults(location.root, entries) });
  }

  reply(request: Request | null): Promise<string> | undefined {
    const id = request?.id ?? null;
    const job = this.latest?.report.job_id === request?.job_id ? this.latest : null;
    switch (request?.command) {
      case 'open_vehicle':
      case 'open_vehicle_project':
      case 'new_project_from_template':
      case 'new_project_from_example':
        return this.service.exchange(JSON.stringify(request)).then(line => {
          if (JSON.parse(line).ok) this.project = Symbol();
          return line;
        });
      case 'list_results':
      case 'run_size':
      case 'delete_project':
      case 'delete_results':
      case 'list_vehicle_projects':
        // Save As uses the modelling service's list for the destination directory.
        if (request.command === 'list_vehicle_projects' && request.folder === undefined) return undefined;
        return this.files(request).catch(error => jobRefusal(id, error.message));
      case 'start_job':
        if (this.starting || this.latest?.report.status === 'running') return Promise.resolve(jobRefusal(id, 'a computation is already in progress'));
        this.starting = this.start(id).catch((error) => jobRefusal(id, error.message)).finally(() => { this.starting = null; });
        return this.starting;
      case 'get_job':
        return Promise.resolve(this.starting).then(() => this.answer(id));
      case 'cancel_job':
        if (!job) break;
        return job.cancel().then(() => this.answer(id, job));
      case 'clear_job':
        if (!job || job.report.status === 'running') break;
        this.latest = null;
        return Promise.resolve(serverAnswer(id, { job: null }));
      default:
        return undefined;
    }
    return Promise.resolve(jobRefusal(id, 'no matching project job'));
  }

  async stop(): Promise<void> {
    await this.starting;
    await this.latest?.cancel();
  }
}
