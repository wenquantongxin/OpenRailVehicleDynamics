import type { CurvePoint, TimeCurve } from '../service/vehicle_modeling_service_protocol.ts';
import { numberFromText } from './decimal_number_text_reading.ts';
import type { EntryReading } from './typed_property_field_commit_rules.ts';

// What a curve table holds while it is edited: a text for each of the
// property's row fields in each row. Rows are added at the end and removed
// anywhere, the first row of an empty curve included, and the whole curve is
// read at once, so that it is committed as one edit.

/** The texts of a curve table, a row of texts per curve row, in the order of the row fields. */
export type CurveEntry = readonly (readonly string[])[];

/** The texts a curve shows: every number with its full precision. */
export function curveEntryOf(curve: readonly CurvePoint[], rowFields: readonly string[]): CurveEntry {
  return curve.map((row) => rowFields.map((rowField) => String(row[rowField])));
}

export function withRowAdded(entry: CurveEntry, rowFields: readonly string[]): CurveEntry {
  return [...entry, rowFields.map(() => '')];
}

export function withRowRemoved(entry: CurveEntry, row: number): CurveEntry {
  return entry.filter((_, index) => index !== row);
}

export function withCellText(entry: CurveEntry, row: number, column: number, text: string): CurveEntry {
  return entry.map((texts, rowIndex) => (rowIndex === row ? texts.map((each, columnIndex) => (columnIndex === column ? text : each)) : texts));
}

/**
 * Reads the whole table against the curve it shows: a text that is no number
 * is pointed at by its place counted row by row, and a table that states the
 * curve shown is unchanged.
 */
export function readCurveEntry(entry: CurveEntry, rowFields: readonly string[], current: readonly CurvePoint[]): EntryReading<CurvePoint[]> {
  const rows: CurvePoint[] = [];
  for (const [rowIndex, texts] of entry.entries()) {
    const values = texts.map(numberFromText);
    const column = values.indexOf(null);
    if (column >= 0) return { outcome: 'unreadable', at: rowIndex * rowFields.length + column };
    rows.push(Object.fromEntries(rowFields.map((rowField, index) => [rowField, values[index]!])));
  }
  const unchanged = rows.length === current.length && rows.every((row, index) => rowFields.every((rowField) => row[rowField] === current[index]![rowField]));
  return unchanged ? { outcome: 'unchanged' } : { outcome: 'changed', value: rows };
}

export const timeFields = ['time_seconds', 'value'] as const;

/** Parse the whole clipboard before replacing any cells. Keep the original decimal text. */
export function pastedRows(text: string): CurveEntry {
  return text.replace(/\r?\n$/, '').split(/\r?\n/).map((line) => line.split('\t'));
}

export interface TimeInputError {
  message: string;
  messageZh: string;
  at: number | null;
}

export function readTimeRows(rows: CurveEntry): { points: TimeCurve['points'] } | TimeInputError {
  const points: TimeCurve['points'] = [];
  for (const [i, cells] of rows.entries()) {
    if (cells.length !== 2)
      return { message: `Row ${i + 1} needs two columns`, messageZh: `第 ${i + 1} 行应有两列`, at: null };
    const time = numberFromText(cells[0]!);
    const value = numberFromText(cells[1]!);
    if (time === null || value === null) {
      const column = time === null ? 1 : 2;
      return {
        message: `Enter a finite number in row ${i + 1}, column ${column}`,
        messageZh: `第 ${i + 1} 行第 ${column} 列应填有限数`,
        at: 2 * i + column - 1,
      };
    }
    if (i && time <= points[i - 1]!.time_seconds)
      return { message: `Time must increase from row ${i} to ${i + 1}`, messageZh: `第 ${i + 1} 行时刻须晚于第 ${i} 行`, at: 2 * i };
    points.push({ time_seconds: time, value });
  }
  if (points.length < 2) return { message: 'Enter at least two rows', messageZh: '至少需要两行', at: null };
  return { points };
}
