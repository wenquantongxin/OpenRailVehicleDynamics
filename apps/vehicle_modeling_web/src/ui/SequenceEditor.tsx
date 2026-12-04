import { useState } from 'react';

import type { PropertySubject, SequenceTable } from '../service/vehicle_modeling_service_protocol.ts';
import type { VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { ActionRefusal } from './ActionRefusal.tsx';
import type { ReactNode } from 'react';

export function SequenceEditor({ table, selected, session, children, onSelect }: {
  table: SequenceTable;
  selected: number | null;
  session: VehicleEditingSession;
  children: ReactNode;
  onSelect: (subject: PropertySubject | null) => void;
}) {
  const [choice, setChoice] = useState('');
  const insertChoice = table.choices.find((option) => option.value === choice) ?? table.choices[0]!;
  const insert = (index: number, source: string) => {
    void session.editSequence(table.location, index, { operation: 'insert', choice: insertChoice.value }, source);
  };
  const move = (offset: number, source: string) => {
    if (selected !== null) void session.editSequence(table.location, selected, { operation: 'move', to: selected + offset }, source);
  };
  const remove = (source: string) => {
    if (selected !== null) void session.editSequence(table.location, selected, { operation: 'remove' }, source);
  };
  const button = (source: string, label: string, disabled: boolean, apply: (source: string) => void) => <>
    <button className="chip" disabled={disabled} onClick={() => apply(source)}>{label}</button>
    <ActionRefusal refusal={session.state.commandRefusal} source={source} />
  </>;
  return (
    <section className="sequence-editor" aria-label={titleText(table.title)}>
      <div className="sequence-head">
        <h2><BilingualTitleText title={table.title} /></h2>
        <button className="chip" onClick={() => onSelect(null)}>Close 关闭</button>
      </div>
      <div className="sequence-actions">
        <select className="token-select" aria-label="Row type 行类型" value={insertChoice.value} onChange={(event) => setChoice(event.target.value)}>
          {table.choices.map((option) => <option key={option.value} value={option.value}>{titleText(option.title)}</option>)}
        </select>
        {button('append', 'Append 追加', false, (source) => insert(table.rows.length, source))}
        {button('insert', 'Insert before 前插', selected === null, (source) => selected !== null && insert(selected, source))}
        {button('move_up', '↑ 上移', selected === null || selected === 0, (source) => move(-1, source))}
        {button('move_down', '↓ 下移', selected === null || selected + 1 === table.rows.length, (source) => move(1, source))}
        {button('remove_row', 'Remove 删除', selected === null, remove)}
      </div>
      <div className="sequence-scroll">
        <table>
          <thead>
            <tr>
              <th scope="col">#</th>
              {table.columns.map((column) => <th scope="col" key={column.title.en}>
                <BilingualTitleText title={column.title} /> {column.unit && <small>({column.unit})</small>}
              </th>)}
            </tr>
          </thead>
          <tbody>
            {table.rows.map((row, index) => (
              <tr key={index} className={selected === index ? 'selected' : ''} onClick={() => onSelect(row.subject)}>
                <th scope="row"><button className="chip" aria-current={selected === index || undefined}>{row.label}</button></th>
                {row.cells.map((value, column) =>
                  <td key={column}>{value === null ? '—' : typeof value === 'number' ? value : <BilingualTitleText title={value} />}</td>)}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      {children}
    </section>
  );
}
