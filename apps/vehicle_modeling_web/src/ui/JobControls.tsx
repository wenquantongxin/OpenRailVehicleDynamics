import { useState } from 'react';

import type { JobAction, SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { IconButton } from './IconButton.tsx';
import { RunPath, RunProgress, RunStatus, RunTime } from './RunDetails.tsx';

export function JobControls({ job, refusal, canRun, busy, onAction, onViewResults }: {
  job: SessionState['job'];
  refusal: SessionState['commandRefusal'];
  canRun: boolean;
  busy: boolean;
  onAction: (action: JobAction) => void;
  onViewResults: (directory: string) => void;
}) {
  const [expanded, setExpanded] = useState(false);
  const running = job?.status === 'running';
  const visible = job && (job.current_project || running || job.reason || job.registration_error);
  const directory = job?.result_directory;
  const path = directory ?? job?.failure_record;
  const stopped = job?.status === 'completed' && job.reason !== null;

  return (
    <section className="job-controls" aria-label="Job 任务">
      <div className="toolbar-group job-buttons">
        <IconButton icon="run" en="Run" zh="运行" disabled={!canRun || busy || running} onClick={() => onAction({ command: 'start_job' })} />
        {visible && <>
          <span className="job-summary" role="status">
            {!job.current_project && <span className="job-background">Background <span className="zh">后台</span></span>}
            <RunStatus status={stopped ? 'stopped_by_constraints' : job.status} />
            <span className="job-name" title={job.project_name}>{job.project_name}</span>
            {running ? <RunProgress run={job} /> : <RunTime start={job.started_at} short />}
          </span>
          {directory && <button type="button" className="chip" disabled={busy}
            onClick={() => onViewResults(directory)}>View results <span className="zh">查看结果</span></button>}
          <IconButton icon="more" en="Job details" zh="任务详情" aria-expanded={expanded}
            aria-controls="job-details" onClick={() => setExpanded(!expanded)} />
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
          Could not register this run <span className="zh">运行记录登记失败</span> · {job.registration_error}
        </div>}
        <div id="job-details" className="job-details" hidden={!expanded}>
          <strong>{job.project_name}</strong>
          <RunTime start={job.started_at} />
          {running && job.phase ? <span>Stage <span className="zh">阶段</span> · {job.phase}</span> : <RunProgress run={job} />}
          {path && <span>{job.result_directory ? <>Result directory <span className="zh">结果目录</span></>
            : <>Failure record <span className="zh">失败记录</span></>} <RunPath path={path} /></span>}
        </div>
      </>}
    </section>
  );
}
