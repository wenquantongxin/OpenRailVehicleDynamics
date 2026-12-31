import { onDevice } from '../service/modeling_transport.ts';
import type { JobAction, SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { IconButton } from './IconButton.tsx';

const statusTitles = {
  running: { en: 'Running', zh: '运行中' },
  completed: { en: 'Completed', zh: '已完成' },
  cancelled: { en: 'Cancelled', zh: '已取消' },
  failed: { en: 'Failed', zh: '失败' },
};
const seconds = new Intl.NumberFormat('en', { maximumSignificantDigits: 6, useGrouping: false });

export function JobControls({ job, refusal, canRun, busy, onAction, onViewResults }: {
  job: SessionState['job'];
  refusal: SessionState['commandRefusal'];
  canRun: boolean;
  busy: boolean;
  onAction: (action: JobAction) => void;
  onViewResults: (directory: string) => void;
}) {
  const running = job?.status === 'running';
  return (
    <section className="job-controls" aria-label="Job 任务">
      <div className="job-actions">
        <div className="toolbar-group job-buttons">
          <IconButton icon="run" en="Run" zh="运行" disabled={!canRun || busy || running} onClick={() => onAction({ command: 'start_job' })} />
          {job?.time_seconds != null && job.end_time_seconds !== null && (
            <span className="job-progress">
              <progress aria-label="Progress 进度" value={job.time_seconds} max={job.end_time_seconds} />
              {seconds.format(job.time_seconds)} / {seconds.format(job.end_time_seconds)} s
            </span>
          )}
          {job && (running
              ? !onDevice && <IconButton icon="cancel" en="Cancel" zh="取消" disabled={busy} onClick={() => onAction({ command: 'cancel_job', job_id: job.job_id })} />
              : <IconButton icon="clear" en="Clear" zh="清除" disabled={busy} onClick={() => onAction({ command: 'clear_job', job_id: job.job_id })} />)}
        </div>
        <ActionRefusal refusal={refusal} source="start_job" />
        {job && <ActionRefusal refusal={refusal} source={running ? 'cancel_job' : 'clear_job'} />}
      </div>
      {job && <div className="job-summary">
        <strong role="status"><BilingualTitleText title={statusTitles[job.status]} /></strong>
        <span>{job.project_name}</span>
        {job.timing && <span className="job-timing">{job.timing}</span>}
        {running && job.phase && <span>Stage <span className="zh">阶段</span> · {job.phase}</span>}
        {job.result_directory && <div className="job-detail">Result directory <span className="zh">结果目录</span> · <code>{job.result_directory}</code>{' '}
          <button type="button" className="chip" onClick={() => onViewResults(job.result_directory!)}>View results <span className="zh">查看结果</span></button>
        </div>}
        {job.reason && <div className="job-detail" role="alert">{job.reason}</div>}
        {job.failure_record && <div className="job-detail">Failure record <span className="zh">失败记录</span> · <code>{job.failure_record}</code></div>}
      </div>}
    </section>
  );
}
