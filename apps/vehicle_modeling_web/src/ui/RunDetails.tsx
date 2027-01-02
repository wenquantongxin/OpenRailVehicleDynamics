import { useRef, useState } from 'react';

import type { ProjectJob, WebRun } from '../service/project_job.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { IconButton } from './IconButton.tsx';
import { formatResultValue } from './result_display_format.ts';

const titles = {
  running: { en: 'Computing in background', zh: '后台计算' },
  completed: { en: 'Completed', zh: '已完成' },
  stopped_by_constraints: { en: 'Stopped by constraints', zh: '约束提前停止' },
  cancelled: { en: 'Cancelled', zh: '已取消' },
  failed: { en: 'Failed', zh: '失败' },
};

export function RunStatus({ status }: { status: ProjectJob['status'] | WebRun['status'] }) {
  return <strong className={`run-status ${status}`}><BilingualTitleText title={titles[status]} /></strong>;
}

export function RunTime({ start, short = false }: { start: string; short?: boolean }) {
  const date = new Date(start);
  return <time dateTime={start} title={date.toLocaleString()}>
    {!short && date.toLocaleDateString('sv-SE') + ' '}
    {date.toLocaleTimeString('en-GB', short ? undefined : {
      hour: '2-digit', minute: '2-digit', second: '2-digit', fractionalSecondDigits: 3,
    })}
  </time>;
}

export function RunProgress({ run }: { run: WebRun | ProjectJob }) {
  if (run.time_seconds === null || run.end_time_seconds === null) return null;
  return <span className="run-progress" title={`${run.time_seconds} / ${run.end_time_seconds} s`}>
    {run.status === 'running' && <progress aria-label="Progress 进度" value={run.time_seconds} max={run.end_time_seconds} />}
    {formatResultValue(run.time_seconds)} / {formatResultValue(run.end_time_seconds)} s
  </span>;
}

export function RunPath({ path }: { path: string }) {
  const text = useRef<HTMLElement>(null);
  const [copied, setCopied] = useState<boolean | null>(null);

  async function copy() {
    try {
      await navigator.clipboard.writeText(path);
      setCopied(true);
    } catch {
      // The modelling server is also used over HTTP on a local network.
      if (!text.current) return;
      window.getSelection()?.selectAllChildren(text.current);
      setCopied(document.execCommand('copy'));
    }
  }

  return <span className="run-path">
    <code ref={text}>{path}</code>
    <IconButton icon="copy" en="Copy path" zh="复制路径" onClick={copy} onBlur={() => setCopied(null)} />
    {copied !== null && <span role="status">{copied
      ? <>Copied <span className="zh">已复制</span></>
      : <>Copy the selected path <span className="zh">请手动复制选中的路径</span></>}</span>}
  </span>;
}
