import type { ProjectJob } from '../service/project_job.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';

const statusTitles = {
  running: { en: 'Running', zh: '运行中' },
  completed: { en: 'Completed', zh: '已完成' },
  cancelled: { en: 'Cancelled', zh: '已取消' },
  failed: { en: 'Failed', zh: '失败' },
};
const seconds = new Intl.NumberFormat('en', { maximumSignificantDigits: 6, useGrouping: false });

export function JobControls({ job, canRun, busy, onRun, onCancel }: {
  job: ProjectJob | null;
  canRun: boolean;
  busy: boolean;
  onRun: () => void;
  onCancel: (id: number) => void;
}) {
  const running = job?.status === 'running';
  return (
    <section className="job-controls" aria-label="Job 任务">
      <button type="button" className="chip" disabled={!canRun || busy || running} onClick={onRun}>
        Run <span className="zh">运行</span>
      </button>
      {running && <button type="button" className="chip" disabled={busy} onClick={() => onCancel(job.job_id)}>
        Cancel <span className="zh">取消</span>
      </button>}
      {job && <>
        <strong role="status"><BilingualTitleText title={statusTitles[job.status]} /></strong>
        <span>{job.project_name} · Revision <span className="zh">修订</span> {job.project_revision}</span>
        {running && job.phase && <span>Stage <span className="zh">阶段</span> · {job.phase}</span>}
        {job.time_seconds !== null && job.end_time_seconds !== null && (
          <span className="job-progress">
            <progress aria-label="Progress 进度" value={job.time_seconds} max={job.end_time_seconds} />
            {seconds.format(job.time_seconds)} / {seconds.format(job.end_time_seconds)} s
          </span>
        )}
        {job.result_directory && <div className="job-detail">Result directory <span className="zh">结果目录</span> · <code>{job.result_directory}</code></div>}
        {job.reason && <div className="job-detail" role="alert">{job.reason}</div>}
        {job.failure_record && <div className="job-detail">Failure record <span className="zh">失败记录</span> · <code>{job.failure_record}</code></div>}
      </>}
    </section>
  );
}
