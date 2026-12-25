import type { ElementKindDescription } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { ElementReferencePicker } from './ElementReferencePicker.tsx';
import { NumberTextInputs } from './NumberTextInputs.tsx';
import {
  exchangeRows, type ReferenceNumberDescription, type ReferenceNumberEntry,
} from './reference_number_row_entries.ts';

export function ReferenceNumberTable(props: {
  description: ReferenceNumberDescription;
  entry: ReferenceNumberEntry;
  kinds: readonly ElementKindDescription[];
  disabled: boolean;
  unreadableAt: number | null;
  refused: boolean;
  onChange: (rows: ReferenceNumberEntry) => void;
  onEnter?: () => void;
}) {
  const { description, entry, disabled, onChange } = props;
  const [reference, amount] = description.rowFields;
  const title = description.rowFieldTitles[reference]!;
  const numberLabel = titleText(description.rowFieldTitles[amount]!);
  const change = (index: number, row: ReferenceNumberEntry[number]) =>
    onChange(entry.map((held, position) => position === index ? row : held));
  return (
    <div className="curve-rows">
      <table className="curve-table reference-number-table"
        aria-label={titleText(description.title)}>
        <thead>
          <tr>
            {description.rowFields.map(field => (
              <th key={field} scope="col">
                <BilingualTitleText title={description.rowFieldTitles[field]!} />
              </th>
            ))}
            <th aria-hidden="true" />
          </tr>
        </thead>
        <tbody>
          {entry.map((row, index) => (
            <tr key={index}>
              <td>
                <ElementReferencePicker
                  description={{ ...description, valueKind: 'element_reference', optional: false,
                    title: { en: title.en + ' ' + (index + 1), zh: title.zh } }}
                  elements={description.candidates}
                  kinds={props.kinds}
                  value={row.reference}
                  disabled={disabled}
                  refused={props.refused}
                  onChoose={name => change(index, { ...row, reference: name ?? undefined })}
                />
              </td>
              <td>
                <NumberTextInputs
                  label={numberLabel + ' ' + (index + 1)}
                  texts={[row.text]}
                  changed={[false]}
                  unreadableAt={props.unreadableAt === index ? 0 : null}
                  refused={props.refused}
                  readOnly={disabled}
                  onText={(_, text) => change(index, { ...row, text })}
                  onKeyDown={event => { if (event.key === 'Enter') props.onEnter?.(); }}
                />
              </td>
              <td>
                <button type="button" className="row-move" title="Move up · 上移"
                  aria-label={'Move up row ' + (index + 1)} disabled={disabled || index === 0}
                  onClick={() => onChange(exchangeRows(entry, index, index - 1))}>↑</button>
                <button type="button" className="row-move" title="Move down · 下移"
                  aria-label={'Move down row ' + (index + 1)}
                  disabled={disabled || index === entry.length - 1}
                  onClick={() => onChange(exchangeRows(entry, index, index + 1))}>↓</button>
                <button type="button" className="row-remove" title="Remove row · 删除行"
                  aria-label={'Remove row ' + (index + 1)} disabled={disabled}
                  onClick={() => onChange(entry.filter((_, at) => at !== index))}>×</button>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      <button type="button" className="chip row-add" disabled={disabled}
        onClick={() => onChange([...entry, { reference: undefined, text: '' }])}>
        <span className="en">+ Add row</span>
        <span className="zh">添加行</span>
      </button>
    </div>
  );
}
