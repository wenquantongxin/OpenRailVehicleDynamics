import { memo, useEffect, useMemo, useState } from 'react';

import type { IndexedChannel, ResultCurvesSession, ResultTable } from '../session/result_curves_session.ts';
import { titleText } from './BilingualTitleText.tsx';
import { formatResultValue } from './result_display_format.ts';

function nameOf(channel: IndexedChannel) {
  const label = channel.title ? titleText(channel.title) : channel.quantity;
  const joint = channel.joint_name ? channel.joint_name + ' · ' : '';
  const patch = channel.patch_ordinal === null ? '' : ` #${channel.patch_ordinal}`;
  return joint + label + patch;
}

export function quantityName(channel: IndexedChannel, channels: IndexedChannel[]) {
  const name = nameOf(channel);
  const duplicate = channels.some(other => other !== channel && other.object === channel.object &&
    other.reference_frame === channel.reference_frame && other.unit === channel.unit && nameOf(other) === name);
  return duplicate ? `${name} · ${channel.column_name}` : name;
}

export function cursorValue(sample: ResultTable['sample'], index: number) {
  if (sample?.error) return '!';
  if (!sample?.data) return '…';
  const value = sample.data.values.get(index);
  return value == null ? '—' : formatResultValue(value);
}

function Branch({ name, expanded, count, toggle }: {
  name: string; expanded: boolean; count: number; toggle: () => void;
}) {
  return <button type="button" className="result-branch" aria-expanded={expanded} onClick={toggle}>
    <span className={expanded ? 'chevron open' : 'chevron'} aria-hidden="true" />
    <span>{name}</span>
    {count > 0 && <span className="result-count">{count}</span>}
  </button>;
}

function toggled(keys: Set<string | null>, key: string | null) {
  const next = new Set(keys);
  if (!next.delete(key)) next.add(key);
  return next;
}

const TableBranch = memo(function TableBranch({ session, name, channels, selected, only, sample, error }: {
  session: ResultCurvesSession; name: string; channels: ResultTable['channels'];
  selected: IndexedChannel[]; only: boolean; sample?: ResultTable['sample']; error?: string;
}) {
  const [expanded, setExpanded] = useState(new Set<string | null>());
  const [folded, setFolded] = useState(new Set<string | null>());
  const objects = useMemo(() => {
    const groups = new Map<string, IndexedChannel[]>();
    for (const channel of channels?.data ?? []) {
      if (!groups.has(channel.object)) groups.set(channel.object, []);
      groups.get(channel.object)!.push(channel);
    }
    return groups;
  }, [channels]);
  // Keep the ordinary expansion state while inspecting only the checked paths.
  useEffect(() => { if (!only && folded.size) setFolded(new Set()); }, [only, folded.size]);
  // The table can have the same name as one of its objects.
  const open = (key: string | null) => only ? !folded.has(key) : expanded.has(key);
  const toggle = (key: string | null) => (only ? setFolded : setExpanded)(keys => toggled(keys, key));
  const chosen = selected.filter(channel => channel.table === name);
  if (only && !chosen.length) return null;

  return <div className="result-table" data-table={name}>
    <Branch name={name} expanded={open(null)} count={chosen.length} toggle={() => {
      if (!open(null)) void session.loadChannels(name);
      toggle(null);
    }} />
    {error && <div className="result-error" role="alert">{error}{' '}
      <button className="chip" type="button" onClick={() => void session.retry(name)}>Retry <span className="zh">重试</span></button>
    </div>}
    {open(null) && <>
      {channels && !channels.data && !channels.error &&
        <p role="status">Loading… <span className="zh">读取中…</span></p>}
      {channels?.data?.length === 0 && <p>No channels <span className="zh">暂无可用通道</span></p>}
      {Array.from(objects, ([object, group]) => {
        const count = chosen.filter(channel => channel.object === object).length;
        if (only && !count) return null;
        return <div className="result-object" data-object={object} key={object}>
          <Branch name={object} expanded={open(object)} count={count} toggle={() => toggle(object)} />
          {open(object) && group.map(channel => {
            const checked = chosen.includes(channel);
            if (only && !checked) return null;
            return <label className="result-quantity" key={channel.index} title={channel.column_name}>
              <input type="checkbox" checked={checked} onChange={() => void session.toggleChannel(name, channel.index)} />
              <span>{quantityName(channel, group)}
                {channel.reference_frame && <small>{channel.reference_frame}</small>}
              </span>
              <span className="result-unit">{only && <output aria-live="off">{cursorValue(sample, channel.index)} </output>}{channel.unit}</span>
            </label>;
          })}
        </div>;
      })}
    </>}
  </div>;
});

export function ResultChannelTree({ session }: { session: ResultCurvesSession }) {
  const { tables, selected } = session.state;
  const [only, setOnly] = useState(false);
  useEffect(() => { if (!selected.length) setOnly(false); }, [selected.length]);
  return <section className="result-channels" aria-label="Quantities 物理量">
    <div className="result-selection">
      <strong>Selected <span className="zh">已选</span> {selected.length}</strong>
      <button type="button" className="chip" disabled={!selected.length} aria-pressed={only}
        onClick={() => setOnly(!only)}>Selected only <span className="zh">只看已选</span></button>
      <button type="button" className="chip" disabled={!selected.length} onClick={() => session.clearSelection()}>
        Clear <span className="zh">清空</span>
      </button>
    </div>
    <div className="result-tree">
      {Array.from(tables, ([name, table]) =>
        <TableBranch key={name} name={name} session={session} channels={table.channels} only={only}
          selected={selected} sample={only ? table.sample : undefined}
          error={table.channels?.error ?? table.curves?.error ?? table.sample?.error} />)}
    </div>
  </section>;
}
