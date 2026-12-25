import type {
  PropertyDescription, ReferenceNumberRow,
} from '../service/vehicle_modeling_service_protocol.ts';
import { numberFromText } from './decimal_number_text_reading.ts';
import type { EntryReading } from './typed_property_field_commit_rules.ts';

export type ReferenceNumberDescription =
  Extract<PropertyDescription, { valueKind: 'reference_number_rows' }>;

export type ReferenceNumberEntry = readonly { reference: string | undefined; text: string }[];

export function rowEntriesOf(
  current: readonly ReferenceNumberRow[], [reference, amount]: readonly [string, string],
): ReferenceNumberEntry {
  return current.map(row => ({ reference: String(row[reference]), text: String(row[amount]) }));
}

export function exchangeRows(
  entry: ReferenceNumberEntry, index: number, other: number,
): ReferenceNumberEntry {
  const rows = [...entry];
  [rows[index], rows[other]] = [rows[other]!, rows[index]!];
  return rows;
}

// The picker and number input keep their drafts together. The service checks
// references after the whole edit, including an exchange of two references.
export function readReferenceNumberRows(
  entry: ReferenceNumberEntry, [reference, amount]: readonly [string, string],
  current?: readonly ReferenceNumberRow[],
): EntryReading<ReferenceNumberRow[]> {
  const value: ReferenceNumberRow[] = [];
  for (const [index, row] of entry.entries()) {
    const number = numberFromText(row.text);
    if (number === null) return { outcome: 'unreadable', at: index };
    value.push({ [reference]: row.reference ?? '', [amount]: number });
  }
  if (current?.length === value.length && current.every((row, index) =>
    row[reference] === value[index]![reference] && row[amount] === value[index]![amount]))
    return { outcome: 'unchanged' };
  return { outcome: 'changed', value };
}
