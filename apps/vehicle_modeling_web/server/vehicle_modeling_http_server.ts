import { createReadStream } from 'node:fs';
import { realpath, stat } from 'node:fs/promises';
import { createServer } from 'node:http';
import type { IncomingMessage, ServerResponse } from 'node:http';
import { extname, resolve, sep } from 'node:path';

import { createAssistantService, type AssistantOptions } from './assistant_service.ts';
import { JsonLineCommandProcess } from './json_line_command_process.ts';
import { prepareEditableExamples } from './prepare_editable_examples.ts';
import { sameFile } from './project_files.ts';
import { readWebRun } from './project_result_directories.ts';
import { ProjectSimulationJobs, type ProjectJobOptions } from './project_simulation_jobs.ts';
import type { ProjectStartingPointCatalogueEntry } from './read_project_starting_point_catalogue.ts';
import { requireOrCreateVehicleProjectsDirectory } from './require_or_create_vehicle_projects_directory.ts';
import type { TerminalConversation } from './terminal_conversation.ts';

export interface VehicleModelingHttpServerOptions extends ProjectJobOptions, AssistantOptions {
  dataRoot: string;
  servicePath: string;
  resultCommand?: string;
  host: string;
  port: number;
  /** The starting points a new project can start from, in catalogue order. */
  startingPoints: ProjectStartingPointCatalogueEntry[];
  /** The person who started the server, asked whether a missing folder of projects is to be created; null where nobody can answer. */
  terminal: TerminalConversation | null;
}

export interface RunningVehicleModelingHttpServer {
  port: number;
  close(): Promise<void>;
}

/** The kinds of file the build writes to dist/. */
const contentTypes: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.png': 'image/png',
};

const jsonHeaders = { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' };

/**
 * Whether a command may come from where the request says it comes from. A
 * page of another origin must not drive the service through the user's
 * browser, so a request naming its origin must name this server's host, as the
 * scene viewer's server requires of its WebSocket upgrades. The Vite
 * development proxy keeps the browser's Host header, so its pages pass.
 */
function fromOwnOrigin(request: IncomingMessage): boolean {
  const origin = request.headers.origin;
  if (origin === undefined) return true;
  try {
    return new URL(origin).host === request.headers.host;
  } catch {
    return false;
  }
}

async function readBody(request: IncomingMessage): Promise<string> {
  const chunks: Buffer[] = [];
  for await (const chunk of request) {
    chunks.push(chunk as Buffer);
  }
  return Buffer.concat(chunks).toString('utf8');
}

/**
 * Starts the service and the HTTP server once the folder of projects is
 * settled, and neither when it is refused; onServiceEnd reports a service that
 * ends on its own.
 */
export async function startVehicleModelingHttpServer(options: VehicleModelingHttpServerOptions, onServiceEnd: (ending: string) => void): Promise<RunningVehicleModelingHttpServer> {
  await requireOrCreateVehicleProjectsDirectory(options.vehicleProjectsDirectory, options.terminal);
  const examplesRoot = resolve(options.vehicleProjectsDirectory, 'examples');
  const startingPoints = await prepareEditableExamples(options.startingPoints, options.dataRoot, examplesRoot);
  // What the interface asks the server itself, answered the same for the server's whole life.
  const assistant = await createAssistantService(options);
  const serverAnswers = new Map([
    ['/api/assistant', JSON.stringify(assistant.providers)],
    ['/api/project_starting_points', JSON.stringify(startingPoints)],
    ['/api/vehicle_projects_directory', JSON.stringify({ directory: options.vehicleProjectsDirectory })],
  ]);
  let reader: JsonLineCommandProcess | undefined;
  const service = new JsonLineCommandProcess(options.servicePath, ['--data-root', options.dataRoot, '--examples-root', examplesRoot],
    (ending) => { void Promise.all([jobs.stop(), reader?.stop()]).then(() => onServiceEnd(ending)); });
  let reading: string | null = null;
  const jobs = new ProjectSimulationJobs(options, service, async (path) => {
    if (reader && await sameFile(reading, path)) {
      await reader.stop();
      reader = undefined;
      reading = null;
    }
  });

  // Readers and edits can proceed independently. A deletion waits for earlier commands
  // and completes before the next open, save, freeze or read.
  let deleting = Promise.resolve();
  const pending = new Set<Promise<void>>();

  async function relayCommand(request: IncomingMessage, response: ServerResponse): Promise<void> {
    let command;
    try {
      command = JSON.parse(await readBody(request));
    } catch {
      response.writeHead(400, jsonHeaders);
      response.end(JSON.stringify({ message: 'the request body is not JSON' }));
      return;
    }
    const remove = command?.command === 'delete_project' || command?.command === 'delete_results';
    const ready = remove ? Promise.all([...pending]) : deleting;
    const answer = ready.then(async () => {
      let answerLine: string;
      switch (command?.command) {
        case 'open_result':
        case 'list_channels':
        case 'read_curves':
        case 'read_sample':
        case 'read_scene':
        case 'read_scene_frames': {
          reader ??= new JsonLineCommandProcess(options.resultCommand ?? 'orvd_read_simulation_results', [],
            () => { reader = undefined; });
          const directory = resolve(command.result_directory);
          reading = directory;
          answerLine = await reader.exchange(JSON.stringify({ ...command, result_directory: directory }));
          if (command.command === 'open_result') {
            const answer = JSON.parse(answerLine);
            if (answer.ok) {
              answer.result.directory = directory;
              answer.result.run = await readWebRun(directory);
              answerLine = JSON.stringify(answer);
            }
          }
          break;
        }
        default:
          answerLine = await (jobs.reply(command) ?? service.exchange(JSON.stringify(command)));
      }
      response.writeHead(200, jsonHeaders);
      response.end(answerLine);
    });
    const done = answer.catch(() => {});
    if (remove) deleting = done;
    pending.add(done);
    try {
      await answer;
    } finally {
      pending.delete(done);
    }
  }

  async function respond(request: IncomingMessage, response: ServerResponse): Promise<void> {
    const pathname = new URL(request.url ?? '/', 'http://localhost').pathname;
    if ((pathname === '/api/command' || pathname === '/api/assistant') && request.method === 'POST') {
      if (!fromOwnOrigin(request)) {
        response.writeHead(403, jsonHeaders);
        response.end(JSON.stringify({ message: 'commands are taken only from pages of this server' }));
      } else if (pathname === '/api/assistant') {
        await assistant.respond(JSON.parse(await readBody(request)), response);
      } else {
        await relayCommand(request, response);
      }
      return;
    }
    if (request.method !== 'GET' && request.method !== 'HEAD') {
      response.writeHead(405);
      response.end();
      return;
    }
    const serverAnswer = serverAnswers.get(pathname);
    if (serverAnswer !== undefined) {
      response.writeHead(200, jsonHeaders);
      response.end(request.method === 'HEAD' ? undefined : serverAnswer);
      return;
    }
    if (pathname.startsWith('/api/')) {
      throw new Error('unknown API path');
    }
    const root = await realpath(options.staticDirectory);
    const path = await realpath(resolve(root, `.${decodeURIComponent(pathname === '/' ? '/index.html' : pathname)}`));
    if (!path.startsWith(root + sep) || !(await stat(path)).isFile()) {
      throw new Error('unknown static file');
    }
    response.writeHead(200, { 'Content-Type': contentTypes[extname(path)] ?? 'application/octet-stream' });
    if (request.method === 'HEAD') response.end();
    else createReadStream(path).on('error', () => response.destroy()).pipe(response);
  }

  const http = createServer((request, response) => {
    respond(request, response).catch(() => {
      if (!response.headersSent) response.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
      response.end('Not found');
    });
  });
  try {
    await new Promise<void>((accept, reject) => {
      http.once('error', reject);
      http.listen(options.port, options.host, () => {
        http.off('error', reject);
        accept();
      });
    });
  } catch (error) {
    await service.stop();
    throw error;
  }
  const address = http.address();
  if (address === null || typeof address === 'string') {
    throw new Error('the HTTP listener has no TCP address');
  }
  return {
    port: address.port,
    close: async () => {
      assistant.stop();
      http.closeAllConnections();
      await new Promise<void>((done) => http.close(() => done()));
      await Promise.all([jobs.stop(), reader?.stop()]);
      await service.stop();
    },
  };
}
