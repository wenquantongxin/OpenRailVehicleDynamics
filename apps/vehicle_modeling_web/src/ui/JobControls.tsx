import type { JobAction, SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { IconButton } from './IconButton.tsx';
import { RunProgress, RunStatus } from './RunDetails.tsx';

export function JobControls({ job, refusal, canRun, busy, onAction, onViewResults }: {
  job: SessionState['job'];
  refusal: SessionState['commandRefusal'];
  canRun: boolean;
  busy: boolean;
  onAction: (action: JobAction) => void;
  onViewResults: (directory: string) => void;
}) {
  const running = job?.status === 'running';
  const visible = job && (job.current_project || running || job.reason || job.registration_error);
  const directory = job?.result_directory;
  const stopped = job?.status === 'completed' && job.reason !== null;

  return (
    <section className="job-controls" aria-label="Job 任务">
      <div className="toolbar-group job-buttons">
        <IconButton icon="run" en="Compute" zh="计算" data-start-job="" disabled={!canRun || busy || running} onClick={() => onAction({ command: 'start_job' })} />
        {visible && <>
          <span className="job-summary" role="status" data-job-status={stopped ? 'stopped_by_constraints' : job.status}>
            <RunStatus status={stopped ? 'stopped_by_constraints' : job.status} />
            {running && <RunProgress run={job} />}
          </span>
          {directory && <button type="button" className="chip" disabled={busy}
            onClick={() => onViewResults(directory)}>View results <span className="zh">查看结果</span></button>}
          {running
            ? <IconButton icon="cancel" en="Cancel" zh="取消" disabled={busy} onClick={() => onAction({ command: 'cancel_job', job_id: job.job_id })} />
            : <IconButton icon="clear" en="Dismiss" zh="关闭提示" disabled={busy} onClick={() => onAction({ command: 'clear_job', job_id: job.job_id })} />}
        </>}
      </div>
      <ActionRefusal refusal={refusal} source="start_job" />
      {visible && <>
        <ActionRefusal refusal={refusal} source={running ? 'cancel_job' : 'clear_job'} />
        {job.reason && <div className="job-notice" role="alert">{job.reason}</div>}
        {job.registration_error && <div className="job-notice" role="alert">
          Could not register this computation <span className="zh">计算记录登记失败</span> · {job.registration_error}
        </div>}
      </>}
    </section>
  );
}
