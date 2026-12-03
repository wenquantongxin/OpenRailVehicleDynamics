/** The job status returned by start_job, get_job and cancel_job. */
export interface ProjectJob {
  job_id: number;
  project_name: string;
  project_revision: number;
  status: 'running' | 'completed' | 'cancelled' | 'failed';
  phase: string | null;
  time_seconds: number | null;
  end_time_seconds: number | null;
  result_directory: string | null;
  failure_record: string | null;
  reason: string | null;
}
