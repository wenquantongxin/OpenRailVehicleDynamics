import { useId, useState } from 'react';

import type { Deletion, ListedRun } from '../service/project_job.ts';
import type { ResultCurvesSession } from '../session/result_curves_session.ts';
import { IconButton } from './IconButton.tsx';
import { DeleteDialog, FolderNavigation } from './ProjectFiles.tsx';
import { RunPath, RunProgress, RunStatus, RunTime } from './RunDetails.tsx';

function fileSize(bytes: number) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 ** 2) return `${(bytes / 1024).toFixed(1)} KiB`;
  return `${(bytes / 1024 ** 2).toFixed(1)} MiB`;
}

function RunName({ run }: { run: ListedRun }) {
  return <>{run.project_name}
    {run.draft && <span className="draft-tag">Unsaved <span className="zh">未保存</span></span>}
    {run.source !== run.project_name && <code className="run-source">{run.source}</code>}
  </>;
}

function RunRow({ run, session, onOpen, checked, toggleSelection }: {
  checked: boolean; toggleSelection: () => void;
  run: ListedRun; session: ResultCurvesSession; onOpen: (directory: string) => void;
}) {
  const details = useId();
  const [expanded, setExpanded] = useState(false);
  const [size, setSize] = useState('');
  const directory = run.result_directory;
  const path = directory ?? run.failure_record;
  const toggle = () => {
    setExpanded(!expanded);
    if (!expanded && !size) void session.runSize(run.name).then(bytes => setSize(fileSize(bytes)), () => setSize('—'));
  };
  return <tbody>
    <tr className={directory === session.state.directory ? 'current-run' : undefined}>
      {session.state.folder !== null && <td className="run-check"><input type="checkbox" checked={checked}
        aria-label={run.name} onChange={toggleSelection} /></td>}
      <th scope="row"><RunName run={run} /></th>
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
    {expanded && <tr className="run-details" id={details}><td colSpan={session.state.folder === null ? 5 : 6}>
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

function group(run: ListedRun) {
  return run.draft ? 'draft' : 'file:' + run.source;
}

export function RunHistory({ session, onDeleted, onClose }: {
  session: ResultCurvesSession; onDeleted: () => void; onClose: () => void;
}) {
  const { results, root, folder, listing, listError, opening, error, hasScene, tables } = session.state;
  const [project, setProject] = useState('');
  const [path, setPath] = useState('');
  const [selected, setSelected] = useState<string[]>([]);
  const [deleting, setDeleting] = useState<ListedRun[]>([]);
  const [outcomes, setOutcomes] = useState<Deletion[]>([]);
  const groups = [...new Set(results.map(group))].sort();
  const filtered = groups.includes(project) ? project : '';
  const rows = filtered ? results.filter(run => group(run) === filtered) : results;
  const chosen = rows.filter(run => selected.includes(run.name));
  const open = (directory: string) => void session.open(directory, onClose);

  async function remove() {
    try {
      setOutcomes(await session.deleteResults(deleting));
    } catch (problem) {
      const error = 'Deletion unconfirmed · 删除未确认 · ' + (problem instanceof Error ? problem.message : String(problem));
      setOutcomes(deleting.map(run => ({ path: run.result_directory ?? run.failure_record, error })));
      await session.refresh();
    }
    setSelected([]);
    onDeleted();
  }

  return <main className="run-history" aria-label="Computation history 计算记录">
    <div className="run-toolbar">
      <h2>Computation history <span className="zh">计算记录</span> <span className="run-count">{rows.length}</span></h2>
      <select value={filtered} aria-label="Project 工程" onChange={event => {
        setProject(event.target.value);
        setSelected([]);
      }}>
        <option value="">All projects · 全部工程</option>
        {groups.map(key => <option key={key} value={key}>{key === 'draft' ? 'Unsaved · 未保存' : key.slice(5)}</option>)}
      </select>
      <IconButton icon="refresh" en="Refresh" zh="刷新" onClick={() => void session.refresh()} disabled={listing} />
      {(tables.size > 0 || hasScene) && <button className="chip" onClick={onClose}>
        Return to result <span className="zh">返回当前结果</span>
      </button>}
    </div>
    {root && <FolderNavigation location={session.state} navigate={next => void session.list(next)} />}
    <div className="run-management">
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
      {folder !== null && rows.length > 0 && <>
        <label className="run-select-all">
          <input type="checkbox" checked={chosen.length === rows.length}
            ref={input => { if (input) input.indeterminate = chosen.length > 0 && chosen.length < rows.length; }}
            onChange={event => setSelected(event.target.checked ? rows.map(run => run.name) : [])} />
          Select all <span className="zh">全选</span>
        </label>
        <button className="chip danger" disabled={!chosen.length || opening || listing}
          onClick={() => setDeleting(chosen)}>Delete <span className="zh">删除</span> ({chosen.length})</button>
      </>}
    </div>
    {deleting.length > 0 && <DeleteDialog en={`Delete results (${deleting.length})?`} zh="删除结果包？"
      cancel={() => setDeleting([])} confirm={remove}>
      <div className="run-deletions">
        {deleting.map(run => <details key={run.name}>
          <summary><RunName run={run} /> · <RunTime start={run.started_at} /> · <RunStatus status={run.status} /></summary>
          <RunPath path={run.result_directory ?? run.failure_record.replace(/[\/]failure_result\.json$/, '')} />
        </details>)}
      </div>
      <p className="dialog-note">All files in these packages will be deleted permanently. Project files will be kept.
        <span className="zh">将永久删除这 {deleting.length} 个结果包内的全部文件，无法恢复。工程文件会保留。</span>
      </p>
    </DeleteDialog>}
    {outcomes.length > 0 && <div className="deletion-report" role="status">
      <IconButton icon="clear" en="Dismiss" zh="关闭提示" onClick={() => setOutcomes([])} />
      {outcomes.map(item => <div key={item.path}>
        {item.error ? <strong className="run-reason">{item.error}</strong> : <strong>Deleted <span className="zh">已删除</span></strong>}
        <RunPath path={item.path} />
      </div>)}
    </div>}
    {(listing || opening) && <p role="status">Loading… <span className="zh">读取中…</span></p>}
    {listError && <p role="alert" className="result-error">{listError}</p>}
    {error && <p role="alert" className="result-error">{error}</p>}
    {rows.length > 0 ? <div className="run-list">
      <table>
        <thead><tr>
          {folder !== null && <th className="run-check" aria-label="Select 选择" />}
          <th>Project <span className="zh">工程</span></th>
          <th>Started <span className="zh">开始时间</span></th>
          <th>Reached / Target <span className="zh">到达 / 目标</span></th>
          <th>Status <span className="zh">状态</span></th>
          <th>Actions <span className="zh">操作</span></th>
        </tr></thead>
        {rows.map(run => <RunRow key={run.name} run={run} session={session} onOpen={open} checked={selected.includes(run.name)}
          toggleSelection={() => setSelected(old => old.includes(run.name) ? old.filter(name => name !== run.name) : [...old, run.name])} />)}
      </table>
    </div> : !listing && !listError && <p className="result-prompt">No computations recorded in this folder. <span className="zh">此目录下暂无计算记录。</span></p>}
  </main>;
}
