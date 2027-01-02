/** The job status returned by start_job, get_job and cancel_job. */
export interface ProjectJob {
  job_id: number;
  project_name: string;
  current_project: boolean;
  started_at: string;
  status: 'running' | 'completed' | 'cancelled' | 'failed';
  phase: string | null;
  time_seconds: number | null;
  end_time_seconds: number | null;
  result_directory: string | null;
  failure_record: string | null;
  reason: string | null;
  registration_error: string | null;
}

/** The web server records each run alongside its published data, without absolute paths. */
export interface WebRun {
  project_name: string;
  started_at: string;
  finished_at: string;
  status: 'completed' | 'stopped_by_constraints' | 'failed';
  time_seconds: number;
  end_time_seconds: number;
  reason: string | null;
  failure_stage: string | null;
}

export type ListedRun = WebRun & { name: string; source: string; draft: boolean } & (
  | { result_directory: string; failure_record: null }
  | { result_directory: null; failure_record: string }
);

export const projectSuffix = '.orvd_project.json';

/** A slash-separated path under the projects folder. Null is the current external folder, read-only. */
export interface FileFolder {
  root: string;
  folder: string | null;
  folders: string[];
}

export type RunSelection = Pick<ListedRun, 'name' | 'started_at' | 'finished_at' | 'status'>;

export interface Deletion {
  path: string;
  error: string | null;
}
