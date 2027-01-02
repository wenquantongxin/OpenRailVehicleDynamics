// The modelling server: serves the built interface and relays its commands
// to the modelling service and a separate, on-demand results reader.
//
// USAGE
//
//   npm run build
//   npm run serve:starting-points -- --vehicle-projects <folder of projects>
//   open http://127.0.0.1:6651/            (a session the service has open is
//                                            resumed; otherwise
//                                            ?starting_point=NAME starts a new
//                                            project from that starting point,
//                                            ?project=NAME opens a saved
//                                            project, and then
//                                            &select=<kind>:<name> selects an element)
//
// For development, run the server as above and `npm run dev` beside it: Vite
// serves the interface on http://127.0.0.1:5183/ and proxies /api to port 6651.
//
// Options are strict key/value pairs:
//   --service PATH               modelling service executable (default orvd_vehicle_modeling_service on PATH)
//   --vehicle-projects DIRECTORY the folder the projects are saved in and opened
//                                from, outside the repository (required); when
//                                it does not exist, a server run in a terminal
//                                asks whether to create it, and one run
//                                without a terminal refuses to start
//   --data-root DIRECTORY         data root for library datasets and mechanisms.
//   --job-command PATH           project worker executable (default orvd_simulate_project on PATH)
//   --result-command PATH        results reader (default orvd_read_simulation_results on PATH)
//   --assistant-config FILE      optional private provider configuration
//   --assistant-records DIRECTORY  conversation records, required with --assistant-config
//   --starting-points FILE       the catalogue of the starting points a new
//                                project can start from (see
//                                read_project_starting_point_catalogue.ts);
//                                defaults to the bundled catalogue
//   --host HOST                  default 127.0.0.1
//   --port PORT                  default 6651
// Paths given here are resolved against the working directory when the server
// starts; under npm that is this app's folder, which holds the catalogue of the
// repository's starting points, project_starting_point_catalogue.json.
//
// HTTP
//   POST /api/command
//     start_job freezes the current draft and starts the worker. get_job returns the
//     latest job. cancel_job takes its job_id and waits for exit and cleanup. clear_job
//     takes the finished job's id and forgets its report. The result is {job}: the job
//     is null when there is no report, otherwise it has job_id, project_name,
//     current_project, started_at, status (running/completed/cancelled/failed), phase, time_seconds,
//     end_time_seconds, result_directory, failure_record, reason and registration_error.
//     Only a completed job has a result directory. Its reason describes a constraint stop, if any.
//     Unavailable values are null, including the enclosing revision.
//     list_results returns one folder and its registered computations (including failures).
//     delete_project and delete_results remove selected items in a folder relative to --vehicle-projects.
//     run_size counts the bytes in one such run, given its result or diagnostic path.
//     open_result, list_channels, read_curves, read_sample, read_scene and read_scene_frames each take a
//     result_directory. A separate results reader answers them and caches the last directory.
//     open_result also returns the absolute directory and the web run, null for an unregistered result.
//     Other commands use the service protocol (apps/vehicle_modeling_web/modeling_service/vehicle_modeling_service.cc).
//     Requests to that service are exchanged one line at a time. A request whose Origin
//     names another host than its Host is refused with 403.
//   GET /api/project_starting_points
//     [{"name", "thumbnail", "title", "description", "category", "open": {"command",
//     "arguments"}}, ...] in catalogue order. "thumbnail" names a PNG under
//     /starting-points/. Each text has "en" and "zh" entries. "open" is
//     the service command that starts a new project from the starting point,
//     new_project_from_template or new_project_from_example, with absolute paths.
//     An example supplies its example_file for importing a subsystem instance.
//   GET /api/vehicle_projects_directory
//     {"directory": "<absolute path>"}: the folder of projects, which the
//     interface passes to the service's commands that take a folder.
//   Anything else is a file of dist/.
//
// The service is started once. If it ends, the server reports why on standard
// error and stops: an interface cannot carry on without its project.

import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

import { readProjectStartingPointCatalogue } from './read_project_starting_point_catalogue.ts';
import { terminalConversation } from './terminal_conversation.ts';
import { startVehicleModelingHttpServer, type VehicleModelingHttpServerOptions } from './vehicle_modeling_http_server.ts';

export const bundledDataRoot = fileURLToPath(new URL('../../../', import.meta.url));

export interface VehicleModelingServerArguments
  extends Omit<VehicleModelingHttpServerOptions, 'staticDirectory' | 'startingPoints' | 'terminal'> {
  startingPointsPath: string;
}

export function parseVehicleModelingServerArguments(args: readonly string[]): VehicleModelingServerArguments {
  let servicePath = 'orvd_vehicle_modeling_service';
  let jobCommand: string | undefined;
  let resultCommand: string | undefined;
  let assistantConfig: string | undefined;
  let assistantRecords: string | undefined;
  let vehicleProjectsDirectory: string | null = null;
  let host = '127.0.0.1';
  let port = 6651;
  let dataRoot = bundledDataRoot;
  let startingPointsPath = fileURLToPath(new URL('../project_starting_point_catalogue.json', import.meta.url));
  const seen = new Set<string>();
  for (let index = 0; index < args.length; index += 2) {
    const key = args[index]!;
    const value = args[index + 1];
    if (value === undefined || value.startsWith('--')) throw new Error(`${key} needs a value`);
    if (seen.has(key)) throw new Error(`${key} is given twice`);
    seen.add(key);
    if (key === '--service') servicePath = resolve(value);
    else if (key === '--job-command') jobCommand = resolve(value);
    else if (key === '--result-command') resultCommand = resolve(value);
    else if (key === '--assistant-config') assistantConfig = resolve(value);
    else if (key === '--assistant-records') assistantRecords = resolve(value);
    else if (key === '--results-root') throw new Error('remove --results-root: results are stored beside each project');
    else if (key === '--vehicle-projects') vehicleProjectsDirectory = resolve(value);
    else if (key === '--data-root') dataRoot = resolve(value);
    else if (key === '--starting-points') startingPointsPath = resolve(value);
    else if (key === '--host') host = value;
    else if (key === '--port') {
      if (!/^\d+$/.test(value) || Number(value) < 1 || Number(value) > 65535) throw new Error('--port needs a port from 1 to 65535');
      port = Number(value);
    } else throw new Error(`unknown option ${key}`);
  }
  if (vehicleProjectsDirectory === null) throw new Error('--vehicle-projects DIRECTORY is required: the folder the projects are saved in');
  return { servicePath, jobCommand, resultCommand, assistantConfig, assistantRecords, vehicleProjectsDirectory, host, port, startingPointsPath, dataRoot };
}

if (process.argv[1] !== undefined && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  try {
    const { startingPointsPath, ...options } = parseVehicleModelingServerArguments(process.argv.slice(2));
    const startingPoints = await readProjectStartingPointCatalogue(startingPointsPath, options.dataRoot);
    const staticDirectory = fileURLToPath(new URL('../dist', import.meta.url));
    const terminal = terminalConversation();
    const server = await startVehicleModelingHttpServer({ ...options, staticDirectory, startingPoints, terminal }, (ending) => {
      process.stderr.write(`The modelling service ${ending}; the modelling server stops.\n`);
      process.exit(1);
    });
    const close = () => {
      process.off('SIGINT', close);
      process.off('SIGTERM', close);
      void server.close();
    };
    process.on('SIGINT', close);
    process.on('SIGTERM', close);
    process.stdout.write(`Multibody modelling: http://${options.host}:${server.port}/\n`);
  } catch (error) {
    process.stderr.write(`${error instanceof Error ? error.message : String(error)}\n`);
    process.exitCode = 1;
  }
}
