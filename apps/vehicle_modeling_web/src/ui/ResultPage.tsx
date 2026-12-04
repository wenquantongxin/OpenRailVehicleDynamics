import { useEffect, useState, useSyncExternalStore } from 'react';

import type { ResultChannel, ResultCurvesSession } from '../session/result_curves_session.ts';
import { titleText } from './BilingualTitleText.tsx';
import { CurvePlot, PlotRangeForm, usePlotPixelWidth } from './CurvePlot.tsx';
import './result_page.css';

function directoryName(directory: string) {
  return directory.split(/[\\/]/).filter(Boolean).at(-1) ?? directory;
}

function quantityName(channel: ResultChannel) {
  const label = channel.title ? titleText(channel.title) : channel.quantity;
  return channel.patch_ordinal === null ? label : `${label} #${channel.patch_ordinal}`;
}

const seconds = new Intl.NumberFormat('en', { maximumFractionDigits: 9, useGrouping: false });

export function ResultPage({ session }: { session: ResultCurvesSession }) {
  const state = useSyncExternalStore(session.subscribe, () => session.state);
  const [path, setPath] = useState('');
  const [plotContainer, pixelWidth] = usePlotPixelWidth();
  useEffect(() => { void session.setPixelWidth(pixelWidth); }, [session, pixelWidth]);

  const { results, directory, object, table, channels, selected } = state;
  const run = results.find((entry) => entry.result_directory === directory);
  const objects = [...new Set(channels.map((channel) => channel.object))];
  const haveTable = table !== '';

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
        {haveTable && <section>
          <label className="result-field">
            <span>Table <span className="zh">数据表</span></span>
            <select value={table} onChange={(event) => void session.selectTable(event.target.value)}>
              {state.tables.map((name) => <option key={name}>{name}</option>)}
            </select>
          </label>
          {objects.length > 0 && <label className="result-field">
            <span>Object <span className="zh">对象</span></span>
            <select value={object} onChange={(event) => session.selectObject(event.target.value)}>
              {objects.map((name) => <option key={name}>{name}</option>)}
            </select>
          </label>}
          {object && <fieldset className="result-quantities">
            <legend>Quantities <span className="zh">物理量</span></legend>
            {channels.map((channel, index) => channel.object === object && (
              <label key={index}>
                <input type="checkbox" checked={selected.includes(index)} onChange={() => void session.toggleChannel(index)} />
                <span>{quantityName(channel)}</span>
                <span className="result-unit">{channel.unit}</span>
              </label>
            ))}
          </fieldset>}
        </section>}
      </aside>

      <section className="result-drawings" aria-label="Curves 曲线">
        <header className="result-heading">
          <h2>{object || <>Curves <span className="zh">曲线</span></>}</h2>
          {directory && <code>{directory}</code>}
        </header>
        {haveTable && <div className="result-timeline">
          <PlotRangeForm key={state.window.join('/')} label="Time window (s) 时间窗 (s)" range={state.window} limits={state.extent}
            resetLabel="Full range 全程" apply={(range) => void (range ? session.setWindow(range) : session.resetWindow())} />
          <label className="result-cursor">
            <span>Cursor <span className="zh">游标</span></span>
            <input type="range" step="any" min={state.window[0]} max={state.window[1]} value={state.cursor}
              aria-label="Cursor (s) 游标 (s)" onChange={(event) => session.setCursor(event.target.valueAsNumber)} />
            <output>{seconds.format(state.cursor)} s</output>
          </label>
        </div>}
        {state.error && <p role="alert" className="result-error">{state.error}</p>}
        {!directory && <p className="result-prompt">Choose a run or open a result directory. <span className="zh">请选择运行记录或打开结果目录。</span></p>}
        {directory && !state.error && !state.loading && selected.length === 0 && (
          <p className="result-prompt">{channels.length
            ? <>Select quantities to plot. <span className="zh">勾选物理量以显示曲线。</span></>
            : <>No channels available. <span className="zh">暂无可用通道。</span></>}</p>
        )}
        {state.loading && <p className="result-prompt" role="status">Loading… <span className="zh">读取中…</span></p>}
        {selected.length > 0 && <p className="result-gesture">Click to place the cursor · Drag to zoom <span className="zh">单击定位游标 · 横向拖动放大</span></p>}
        <div className="result-plots" ref={plotContainer}>
          {selected.map((index) => {
            const channel = channels[index]!;
            const name = quantityName(channel);
            const segments = state.curves.get(index);
            return <figure className="result-plot" key={index}>
              <figcaption><strong>{name}</strong><span>{channel.unit}</span></figcaption>
              {segments && pixelWidth > 0 && <CurvePlot label={`${name} (${channel.unit})`}
                horizontalLabel="Time 时间 (s)" verticalLabel={`(${channel.unit})`} pixelWidth={pixelWidth}
                series={[{ segments }]} interaction={{ range: state.window, cursor: state.cursor,
                  onCursor: (time) => session.setCursor(time), onZoom: (range) => void session.setWindow(range) }} />}
            </figure>;
          })}
        </div>
      </section>
    </main>
  );
}
