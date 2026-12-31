import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, mkdtempSync } from 'node:fs';
import { mkdir, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { createInterface } from 'node:readline';

import type { ProjectJob } from '../src/service/project_job.ts';
import type { JsonLineCommandProcess } from './json_line_command_process.ts';
import {
  jobResultDirectoryName, listProjectResults, projectResultsRoot, type ProjectResultLocation,
} from './project_result_directories.ts';

export interface ProjectJobOptions extends ProjectResultLocation {
  jobCommand?: string;
}

function serverAnswer(id: unknown, result: unknown): string {
  return JSON.stringify({ id, ok: true, revision: null, can_undo: null, can_redo: null, has_unsaved_changes: null, result });
}

function jobRefusal(id: unknown, message: string): string {
  return JSON.stringify({ id, ok: false, error: { subject: null, property: null, message, message_zh: null } });
}

const removeTree = (path: string) => rm(path, { recursive: true, force: true }).catch(console.error);

function runFrozenProject(report: ProjectJob, command: string, file: string, dataRoot: string, snapshot: string, output: string) {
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
    report.end_time_seconds = event.terminal_time_seconds ?? report.end_time_seconds;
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
    } else if (workingDirectories.length && existsSync(output)) {
      // The rename can finish before the worker writes its terminal line. A run that its
      // constraints stopped has its results up to there, and says why.
      outcome = { status: 'completed', phase: 'complete', result_directory: output, reason: stopped };
    } else if (child.killed && signal === 'SIGKILL') {
      outcome = { status: 'cancelled' };
    } else {
      outcome = { status: 'failed', reason: diagnostic || (signal ? `job command ended by ${signal}` : `job command exited with code ${code}`) };
    }
    await Promise.all([snapshot, ...workingDirectories].map(removeTree));
    Object.assign(report, outcome);
  });
  return {
    report,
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
  private starting: Promise<string> | null = null;
  private latest: ReturnType<typeof runFrozenProject> | null = null;
  private readonly options: ProjectJobOptions;
  private readonly service: JsonLineCommandProcess;

  constructor(options: ProjectJobOptions, service: JsonLineCommandProcess) {
    this.options = options;
    this.service = service;
  }

  private async start(id: unknown, revision?: number): Promise<string> {
    const snapshot = mkdtempSync(join(tmpdir(), 'orvd-project-job-'));
    const dataRoot = join(snapshot, 'project');
    try {
      const line = await this.service.exchange(JSON.stringify({ command: 'freeze_project', id, directory: dataRoot }));
      const frozen = JSON.parse(line);
      if (!frozen.ok) {
        await removeTree(snapshot);
        return line;
      }
      if (revision !== undefined && frozen.revision !== revision) {
        await removeTree(snapshot);
        return jobRefusal(id, 'The project changed before the simulation started.');
      }
      const { name, file, source_directory } = frozen.result;
      if (name === '.' || name === '..') throw new Error(`project name '${name}' cannot name a result subdirectory`);
      const root = projectResultsRoot(this.options, source_directory);
      const parent = join(root, name);
      await mkdir(parent, { recursive: true });
      const jobId = ++this.sequence;
      const output = join(parent, jobResultDirectoryName(jobId));
      const report: ProjectJob = {
        job_id: jobId, project_name: name,
        status: 'running', phase: null, time_seconds: null, end_time_seconds: null,
        result_directory: null, failure_record: null, reason: null,
      };
      this.latest = runFrozenProject(report, this.options.jobCommand ?? 'orvd_simulate_project', file, dataRoot, snapshot, output);
      return serverAnswer(id, { job: report });
    } catch (error) {
      await removeTree(snapshot);
      throw error;
    }
  }

  reply(request: { command?: string; id?: unknown; job_id?: unknown; project_directory?: string; revision?: number } | null): Promise<string> | undefined {
    const id = request?.id ?? null;
    const job = this.latest?.report.job_id === request?.job_id ? this.latest : null;
    switch (request?.command) {
      case 'list_results':
        return listProjectResults(projectResultsRoot(this.options, request.project_directory))
          .then((results) => serverAnswer(id, { results }));
      case 'start_job':
        if (this.starting || this.latest?.report.status === 'running') return Promise.resolve(jobRefusal(id, 'a project job is already running'));
        this.starting = this.start(id, request.revision).catch((error) => jobRefusal(id, error.message)).finally(() => { this.starting = null; });
        return this.starting;
      case 'get_job':
        return Promise.resolve(this.starting).then(() => serverAnswer(id, { job: this.latest?.report ?? null }));
      case 'cancel_job':
        if (!job) break;
        return job.cancel().then(() => serverAnswer(id, { job: job.report }));
      case 'clear_job':
        if (!job) break;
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
