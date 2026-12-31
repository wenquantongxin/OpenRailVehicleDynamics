import { requestHost } from './modeling_transport.ts';
/**
 * The folder of projects the modelling server was started with. The interface
 * hands the string to the service's commands as it is and does nothing else
 * with it: which file a project is, the service says.
 */
export async function fetchVehicleProjectsDirectory(serverOrigin: string): Promise<string> {
  const { directory } = (await requestHost(serverOrigin, 'vehicle_projects_directory')) as { directory?: unknown };
  if (typeof directory !== 'string') {
    throw new Error('the modelling server named no folder of projects');
  }
  return directory;
}
