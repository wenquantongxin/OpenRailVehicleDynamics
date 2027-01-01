import { useEffect, useMemo, useRef, useState, useSyncExternalStore, type ReactNode } from 'react';

import type { IndexedChannel, ResultCurvesSession, ResultTable } from '../session/result_curves_session.ts';
import { cursorValue, quantityName, ResultChannelTree } from './ResultChannelTree.tsx';
import { CurvePlot, PlotRangeForm, usePlotPixelWidth } from './CurvePlot.tsx';
import { CursorTimeInput, ScenePlayback } from './ScenePlayback.tsx';
import { formatResultTime } from './result_display_format.ts';
import './result_page.css';

function directoryName(directory: string) {
  return directory.split(/[\\/]/).filter(Boolean).at(-1) ?? directory;
}

function ResultPlot({ session, channel, table, pixelWidth }: {
  session: ResultCurvesSession; channel: IndexedChannel; table: ResultTable; pixelWidth: number;
}) {
  const name = useMemo(() => quantityName(channel, table.channels!.data!), [channel, table.channels]);
  const { index, object, unit } = channel;
  const segments = table.curves?.data?.get(index);
  const series = useMemo(() => segments && [{ segments }], [segments]);
  const { window, cursor } = session.state;
  return <figure className="result-plot" data-table={channel.table} data-index={index}>
    <figcaption>
      <div>
        <small>{channel.table} · {object}</small>
        <strong>{name}</strong>
        {channel.reference_frame && <code>{channel.reference_frame}</code>}
      </div>
      <span><output aria-label="Cursor value 游标数值" aria-live="off">{cursorValue(table.sample, index)}</output> {unit}</span>
      <button type="button" className="chip" aria-label={`Remove ${object} · ${name} 取消选择`}
        onClick={() => void session.toggleChannel(channel.table, index)}>×</button>
    </figcaption>
    {series && pixelWidth > 0 ? <CurvePlot label={`${object} · ${name} (${unit})`}
      horizontalLabel="Time 时间 (s)" verticalLabel={`(${unit})`} pixelWidth={pixelWidth}
      series={series} interaction={{ range: window, cursor,
        onCursor: (time) => session.setCursor(time), onZoom: (range) => void session.setWindow(range) }} />
      : <div className="result-plot-placeholder">{table.curves?.error
          ? <span className="result-error">{table.curves.error}</span>
          : <>Loading… <span className="zh">读取中…</span></>}</div>}
    {channel.non_unique_at_some_sample && (
      <p className="result-ambiguity" role="note">
        This component is not unique at one or more samples in this run.
        The curve shows one of several ways to share the same load.{' '}
        <span className="zh">
          本次运行中，该分量在部分或全部采样时刻不唯一。
          同一载荷有多种分担方式，曲线只展示其中一种。
        </span>
      </p>
    )}
  </figure>;
}

const minimumPlaybackPercent = 20;
const maximumPlaybackPercent = 80;

function ResultPanes({ session, hasScene, hasCurves, children }: {
  session: ResultCurvesSession; hasScene: boolean; hasCurves: boolean; children: ReactNode;
}) {
  const [expanded, setExpanded] = useState(true);
  const [playbackPercent, setPlaybackPercent] = useState(60);
  const grabOffset = useRef(0);
  const showScene = hasScene && expanded;
  const playbackRow = showScene ? `${playbackPercent}fr` : 'auto';
  const curvesRow = showScene && !hasCurves ? 'auto' : `minmax(0, ${100 - playbackPercent}fr)`;
  const resize = (percent: number) => setPlaybackPercent(Math.max(minimumPlaybackPercent, Math.min(maximumPlaybackPercent, percent)));

  return (
    <div className="result-panes" style={{ gridTemplateRows: `${playbackRow} auto ${curvesRow}` }}>
      {hasScene && <ScenePlayback session={session} expanded={expanded} onToggle={() => setExpanded(!expanded)} />}
      {showScene && hasCurves && <div className="result-divider" role="separator" tabIndex={0}
        aria-label="Resize playback and curves 调整回放与曲线区域" aria-orientation="horizontal" aria-controls="playback-view"
        aria-valuemin={minimumPlaybackPercent} aria-valuemax={maximumPlaybackPercent} aria-valuenow={Math.round(playbackPercent)}
        onPointerDown={(event) => {
          if (event.button !== 0 || !event.isPrimary) return;
          grabOffset.current = event.clientY - event.currentTarget.getBoundingClientRect().top;
          event.currentTarget.setPointerCapture(event.pointerId);
        }}
        onPointerMove={(event) => {
          const divider = event.currentTarget;
          if (!divider.hasPointerCapture(event.pointerId)) return;
          const panes = divider.parentElement!.getBoundingClientRect();
          resize(100 * (event.clientY - panes.top - grabOffset.current) / (panes.height - divider.offsetHeight));
        }}
        onKeyDown={(event) => {
          if (event.key !== 'ArrowUp' && event.key !== 'ArrowDown') return;
          event.preventDefault();
          resize(playbackPercent + (event.key === 'ArrowUp' ? -5 : 5));
        }}
      />}
      <div className="result-curve-area">{children}</div>
    </div>
  );
}

export function ResultPage({ session }: { session: ResultCurvesSession }) {
  const state = useSyncExternalStore(session.subscribe, () => session.state);
  const [path, setPath] = useState('');
  const [plotContainer, pixelWidth] = usePlotPixelWidth();
  useEffect(() => { void session.setPixelWidth(pixelWidth); }, [session, pixelWidth]);

  const { results, directory, tables, selected } = state;
  const run = results.find((entry) => entry.result_directory === directory);
  const haveTable = tables.size > 0;
  // All tables use the same output clock. Never reuse the preceding cursor's time.
  const samples = Array.from(tables.values(), table => table.sample);
  const sampleTime = samples.find(sample => sample?.data)?.data?.time;
  const waiting = selected.some(channel => {
    const sample = tables.get(channel.table)?.sample;
    return !sample?.data && !sample?.error;
  });

  return (
    <main className="result-page" aria-label="Results 结果">
      <aside className="result-sidebar">
        <section>
          <label className="result-field">
            <span>Run <span className="zh">运行记录</span></span>
            <select aria-label="Run 运行记录" value={directory} onChange={(event) => void session.open(event.target.value)}>
              <option value="" disabled>{state.listing ? 'Loading… 读取中…' : results.length ? 'Choose a run 选择运行记录' : 'No runs 暂无运行记录'}</option>
              {directory && !run && <option value={directory}>{directoryName(directory)}</option>}
              {results.map((entry) => <option key={entry.result_directory} value={entry.result_directory}>
                {entry.project_name} · {directoryName(entry.result_directory)}
              </option>)}
            </select>
          </label>
          {state.listError && <p role="alert" className="result-error">{state.listError}</p>}
          <details className="result-manual">
            <summary><span>Open directory</span> <span className="zh">打开目录</span></summary>
            <form onSubmit={(event) => { event.preventDefault(); void session.open(path); }}>
              <label className="result-field">
                <span>Result directory <span className="zh">结果目录</span></span>
                <input type="text" spellCheck={false} required value={path} onChange={(event) => setPath(event.target.value)} />
              </label>
              <button className="chip" disabled={!path}>Open <span className="zh">打开</span></button>
            </form>
          </details>
        </section>
        {haveTable && <ResultChannelTree key={directory} session={session} />}
      </aside>

      <section className="result-drawings" aria-label="Curves 曲线">
        <header className="result-heading">
          <h2>Curves <span className="zh">曲线</span></h2>
          {directory && <code>{directory}</code>}
        </header>
        {(haveTable || state.hasScene) && <div className="result-timeline">
          <PlotRangeForm key={state.window.join('/')} label="Time window (s) 时间窗 (s)" range={state.window} limits={state.extent}
            resetLabel="Full range 全程" apply={(range) => void (range ? session.setWindow(range) : session.resetWindow())} />
          <div className="result-cursor">
            <label htmlFor="result-cursor-time">Cursor <span className="zh">游标</span></label>
            <input id="result-cursor-time" type="range" step="any" min={state.window[0]} max={state.window[1]} value={state.cursor}
              aria-label="Cursor (s) 游标 (s)" onChange={(event) => session.setCursor(event.target.valueAsNumber)} />
            <CursorTimeInput key={directory} session={session} />
          </div>
          {selected.length > 0 && <span className="result-sample-time">
            Sample time <span className="zh">采样时刻</span>{' '}
            <output aria-label="Sample time (s) 采样时刻 (s)" aria-live="off">{sampleTime == null
              ? (waiting ? '…' : '—') : formatResultTime(sampleTime, 'nanoseconds')}</output> s
          </span>}
        </div>}
        <ResultPanes key={directory} session={session} hasScene={state.hasScene} hasCurves={selected.length > 0}>
          {state.error && <p role="alert" className="result-error">{state.error}</p>}
          {!directory && <p className="result-prompt">Choose a run or open a result directory. <span className="zh">请选择运行记录或打开结果目录。</span></p>}
          {directory && !state.error && !state.opening && selected.length === 0 && (
            <p className="result-prompt">{haveTable
              ? <>Select quantities to plot. <span className="zh">勾选物理量以显示曲线。</span></>
              : <>No channels available. <span className="zh">暂无可用通道。</span></>}</p>
          )}
          {state.opening && <p className="result-prompt" role="status">Loading… <span className="zh">读取中…</span></p>}
          {selected.length > 0 && <p className="result-gesture">Drag the cursor to scrub · Drag the plot to zoom <span className="zh">拖动游标定位 · 拖选绘图区放大</span></p>}
          <div className="result-plots" ref={plotContainer}>
            {selected.map(channel => <ResultPlot key={`${channel.table}/${channel.index}`} session={session}
              channel={channel} table={tables.get(channel.table)!} pixelWidth={pixelWidth} />)}
          </div>
        </ResultPanes>
      </section>
    </main>
  );
}
