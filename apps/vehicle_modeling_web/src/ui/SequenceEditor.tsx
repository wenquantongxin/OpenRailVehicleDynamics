import { useState } from 'react';

import type { PropertySubject, SequenceTable } from '../service/vehicle_modeling_service_protocol.ts';
import type { VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { SequencePlotView } from './SequencePlotView.tsx';

export function SequenceEditor({ table, selected, session, revision, onSelect }: {
  table: SequenceTable;
  selected: number | null;
  session: VehicleEditingSession;
  revision: number;
  onSelect: (subject: PropertySubject | null) => void;
}) {
  const [choice, setChoice] = useState('');
  const insertChoice = table.choices.find((option) => option.value === choice) ?? table.choices[0]!;
  const insert = (index: number) => {
    void session.editSequence(table.location, index, { operation: 'insert', choice: insertChoice.value });
  };
  const move = (offset: number) => {
    if (selected !== null) void session.editSequence(table.location, selected, { operation: 'move', to: selected + offset });
  };
  const remove = () => {
    if (selected !== null) void session.editSequence(table.location, selected, { operation: 'remove' });
  };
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
        <button className="chip" onClick={() => insert(table.rows.length)}>Append 追加</button>
        <button className="chip" disabled={selected === null} onClick={() => selected !== null && insert(selected)}>Insert before 前插</button>
        <button className="chip" disabled={selected === null || selected === 0} onClick={() => move(-1)}>↑ 上移</button>
        <button className="chip" disabled={selected === null || selected + 1 === table.rows.length} onClick={() => move(1)}>↓ 下移</button>
        <button className="chip" disabled={selected === null} onClick={remove}>Remove 删除</button>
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
      <SequencePlotView session={session} location={table.location} revision={revision} />
    </section>
  );
}
