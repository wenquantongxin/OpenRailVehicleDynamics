import type {
  PropertyReading, ReferenceNumberRow,
} from '../service/vehicle_modeling_service_protocol.ts';
import { FieldRefusalMessage } from './FieldRefusalMessage.tsx';
import { useTypedFieldCommit } from './property_field_commit_hooks.ts';
import {
  readReferenceNumberRows, rowEntriesOf, type ReferenceNumberEntry,
} from './reference_number_row_entries.ts';
import { ReferenceNumberTable } from './ReferenceNumberTable.tsx';
import type { SubjectPropertyRowProps } from './SubjectPropertyValueEditor.tsx';
import { takesTyping } from './typed_property_field_commit_rules.ts';
import { UnreadableNumberMessage } from './UnreadableNumberMessage.tsx';

// Moving focus between pickers and numbers leaves the entire table in progress.
export function ReferenceNumberPropertyEditor(props: Omit<
  SubjectPropertyRowProps, 'property' | 'allowReentry'
> & { property: Extract<PropertyReading, { valueKind: 'reference_number_rows' }> }) {
  const { property, refusal } = props;
  const current = property.value ?? [];
  const { rowFields } = property;
  const { field, type, commit, revert } =
    useTypedFieldCommit<ReferenceNumberEntry, ReferenceNumberRow[]>({
      refusedEntry: refusal === null ? null :
        rowEntriesOf(refusal.value as readonly ReferenceNumberRow[], rowFields),
      read: entry => readReferenceNumberRows(entry, rowFields, current),
      send: rows => props.onCommit(props.subject, property.name, rows),
      onRevert: () => { if (refusal !== null) props.onDismissRefusal(); },
    });
  const disabled = props.frozen || !takesTyping(field);
  return (
    <div onKeyDown={event => { if (event.key === 'Escape') revert(); }}>
      <ReferenceNumberTable
        description={property}
        entry={field.entry ?? rowEntriesOf(current, rowFields)}
        kinds={props.kinds}
        disabled={disabled}
        unreadableAt={field.unreadableAt}
        refused={refusal !== null}
        onChange={rows => type(() => rows)}
        onEnter={() => void commit()}
      />
      {field.entry !== null && (
        <div className="row-edit-actions">
          <button type="button" className="chip primary" disabled={disabled}
            onClick={() => void commit()}>
            Apply rows <span className="zh">应用整表</span>
          </button>
          <button type="button" className="chip" disabled={disabled} onClick={revert}>
            Revert <span className="zh">还原</span>
          </button>
        </div>
      )}
      {field.unreadableAt !== null && <UnreadableNumberMessage row={field.unreadableAt + 1} />}
      {refusal !== null && <FieldRefusalMessage message={refusal.message} />}
    </div>
  );
}
