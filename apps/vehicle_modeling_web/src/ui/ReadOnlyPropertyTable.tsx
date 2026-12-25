import type { ItemTitles } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';

/** Read-only rows, with columns named by the service. */
export function ReadOnlyPropertyTable({ rowFields, titles, rows }: {
  titles: ItemTitles;
  rowFields: readonly string[];
  rows: readonly Readonly<Record<string, string | number>>[];
}) {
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
