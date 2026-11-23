import type { CurvePoint, ItemTitles } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';

/** A curve shown, not edited: its rows as a table, whose columns are the row fields the service names. */
export function ReadOnlyCurveTable({ rowFields, titles, rows }: { titles: ItemTitles; rowFields: readonly string[]; rows: readonly CurvePoint[] }) {
  return (
    <table className="value curve">
      <thead>
        <tr>
          {rowFields.map((rowField) => (
            <th key={rowField}><BilingualTitleText title={titles[rowField]!} /></th>
          ))}
        </tr>
      </thead>
      <tbody>
        {rows.map((row, index) => (
          <tr key={index}>
            {rowFields.map((rowField) => (
              <td key={rowField}>{String(row[rowField])}</td>
            ))}
          </tr>
        ))}
      </tbody>
    </table>
  );
}
