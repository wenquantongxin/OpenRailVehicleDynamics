import { useId, useState } from 'react';

import type { ListedRun } from '../service/project_job.ts';
import type { ResultCurvesSession } from '../session/result_curves_session.ts';
import { IconButton } from './IconButton.tsx';
import { RunPath, RunProgress, RunStatus, RunTime } from './RunDetails.tsx';

function fileSize(bytes: number) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 ** 2) return `${(bytes / 1024).toFixed(1)} KiB`;
  return `${(bytes / 1024 ** 2).toFixed(1)} MiB`;
}

function RunRow({ run, session, onOpen }: {
  run: ListedRun; session: ResultCurvesSession; onOpen: (directory: string) => void;
}) {
  const details = useId();
  const [expanded, setExpanded] = useState(false);
  const [size, setSize] = useState('');
  const directory = run.result_directory;
  const path = directory ?? run.failure_record;
  const toggle = () => {
    setExpanded(!expanded);
    if (!expanded && !size) void session.runSize(path).then(bytes => setSize(fileSize(bytes)), () => setSize('—'));
  };
  return <tbody>
    <tr className={directory === session.state.directory ? 'current-run' : undefined}>
      <th scope="row">{run.project_name}</th>
      <td><RunTime start={run.started_at} /></td>
      <td><RunProgress run={run} /></td>
      <td><RunStatus status={run.status} /></td>
      <td><div className="run-actions">
        {directory === null
          ? <button className="chip" aria-controls={details} aria-expanded={expanded} onClick={toggle}>
            Failure details <span className="zh">失败详情</span>
          </button>
          : <>
            <button className="chip" disabled={session.state.opening} onClick={() => onOpen(directory)}>
              View results <span className="zh">查看结果</span>
            </button>
            <IconButton icon="more" en="Computation details" zh="计算详情" aria-controls={details} aria-expanded={expanded} onClick={toggle} />
          </>}
      </div></td>
    </tr>
    {expanded && <tr className="run-details" id={details}><td colSpan={5}>
      <div className="run-facts">
        {run.failure_stage && <>
          <span>Stage <span className="zh">失败阶段</span> · {run.failure_stage}</span>
          <span>Last accepted <span className="zh">最后接受时刻</span> · {run.time_seconds} s</span>
        </>}
        <span>End <span className="zh">结束</span> · <RunTime start={run.finished_at} /></span>
        <span>Size <span className="zh">大小</span> · {size || '…'}</span>
      </div>
      {run.reason && <p className="run-reason">{run.reason}</p>}
      <RunPath path={path} />
    </td></tr>}
  </tbody>;
}

export function RunHistory({ session, refresh, onClose }: {
  session: ResultCurvesSession; refresh: () => void; onClose: () => void;
}) {
  const { results, root, listing, listError, opening, error, hasScene, tables } = session.state;
  const [project, setProject] = useState('');
  const [path, setPath] = useState('');
  const names = [...new Set(results.map(run => run.project_name))].sort();
  const filtered = project && names.includes(project) ? project : '';
  const rows = filtered ? results.filter(run => run.project_name === filtered) : results;
  const open = (directory: string) => void session.open(directory, onClose);

  return <main className="run-history" aria-label="Computation history 计算记录">
    <div className="run-toolbar">
      <h2>Computation history <span className="zh">计算记录</span> <span className="run-count">{rows.length}</span></h2>
      <select value={filtered} aria-label="Project 工程" onChange={event => setProject(event.target.value)}>
        <option value="">All projects · 全部工程</option>
        {names.map(name => <option key={name}>{name}</option>)}
      </select>
      <IconButton icon="refresh" en="Refresh" zh="刷新" onClick={refresh} disabled={listing} />
      {(tables.size > 0 || hasScene) && <button className="chip" onClick={onClose}>
        Return to result <span className="zh">返回当前结果</span>
      </button>}
    </div>
    {root && <div className="run-root">
      Folder <span className="zh">文件夹</span> <RunPath path={root} />
    </div>}
    <details className="result-manual">
      <summary><span>Open directory</span> <span className="zh">打开目录</span></summary>
      <form onSubmit={event => { event.preventDefault(); open(path); }}>
        <label className="result-field">
          <span>Result directory <span className="zh">结果目录</span></span>
          <input type="text" spellCheck={false} required value={path} onChange={event => setPath(event.target.value)} />
        </label>
        <button className="chip" disabled={!path || opening}>Open <span className="zh">打开</span></button>
      </form>
    </details>
    {(listing || opening) && <p role="status">Loading… <span className="zh">读取中…</span></p>}
    {listError && <p role="alert" className="result-error">{listError}</p>}
    {error && <p role="alert" className="result-error">{error}</p>}
    {rows.length > 0 ? <div className="run-list">
      <table>
        <thead><tr>
          <th>Project <span className="zh">工程</span></th>
          <th>Started <span className="zh">开始时间</span></th>
          <th>Reached / Target <span className="zh">到达 / 目标</span></th>
          <th>Status <span className="zh">状态</span></th>
          <th>Actions <span className="zh">操作</span></th>
        </tr></thead>
        {rows.map(run => <RunRow key={run.result_directory ?? run.failure_record} run={run} session={session} onOpen={open} />)}
      </table>
    </div> : !listing && !listError && <p className="result-prompt">No computations recorded in this folder. <span className="zh">此目录下暂无计算记录。</span></p>}
  </main>;
}
