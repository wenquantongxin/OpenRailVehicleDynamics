import { TimeValueEditor } from './TimeValueEditor.tsx';
import { curveValueKind, type ElementKindDescription, type ElementReference, type PropertyDescription } from '../service/vehicle_modeling_service_protocol.ts';
import { withCellText, withRowAdded, withRowRemoved } from './editable_curve_table_rules.ts';
import { ReferenceNumberTable } from './ReferenceNumberTable.tsx';
import { EditableCurveTable } from './EditableCurveTable.tsx';
import type { FormEntry } from './element_creation_form_rules.ts';
import { ElementReferencePicker } from './ElementReferencePicker.tsx';
import { titleText } from './BilingualTitleText.tsx';
import { NumberTextInputs } from './NumberTextInputs.tsx';
import { RollPitchYawAngleInputs } from './RollPitchYawAngleInputs.tsx';
import { TokenChoiceSelect } from './TokenChoiceSelect.tsx';

/** The input of one property in the creation form, by the property's value kind; it holds what is entered, unsent. */
export function ElementCreationPropertyInput(props: {
  property: PropertyDescription;
  entry: FormEntry;
  elementName?: string;
  /** Body-specific choices when this field is a joint endpoint. */
  candidates?: readonly ElementReference[];
  kinds: readonly ElementKindDescription[];
  disabled: boolean;
  unreadableAt: number | null;
  refused: boolean;
  onEntry: (entry: FormEntry) => void;
}) {
  const { property, entry, disabled, refused, onEntry } = props;
  switch (entry.valueKind) {
    case 'element_name':
    case 'text':
      return (
        <div className="text-field">
          <input
            type="text"
            spellCheck={false}
            autoComplete="off"
            aria-label={titleText(property.title)}
            aria-invalid={refused}
            readOnly={disabled}
            value={entry.text}
            onChange={(event) => onEntry({ ...entry, text: event.target.value })}
          />
        </div>
      );
    case 'time_value':
      return <TimeValueEditor elementName={props.elementName} description={entry.description} input={entry.input} disabled={disabled}
        onApply={async (value) => {
          onEntry({ ...entry, input: typeof value === 'number' ? String(value) : value });
          return true;
        }}>
        {typeof entry.input === 'string' && <div className="number-fields count-1">
          <NumberTextInputs label={titleText(property.title)} texts={[entry.input]} changed={[false]}
            unreadableAt={props.unreadableAt} refused={refused} readOnly={disabled}
            onText={(_, input) => onEntry({ ...entry, input })} />
        </div>}
      </TimeValueEditor>;
    case 'number':
    case 'vector3':
      return (
        <div className={`number-fields count-${entry.texts.length}`}>
          <NumberTextInputs
            label={titleText(property.title)}
            componentTitles={property.valueKind === 'vector3' ? property.componentTitles : undefined}
            texts={entry.texts}
            changed={entry.texts.map(() => false)}
            unreadableAt={props.unreadableAt}
            refused={refused}
            readOnly={disabled}
            onText={(position, text) => onEntry({ ...entry, texts: entry.texts.map((each, index) => (index === position ? text : each)) })}
          />
        </div>
      );
    case 'rotation':
      return (
        <div className="number-fields angle-fields">
          <RollPitchYawAngleInputs
            texts={entry.texts}
            changed={entry.texts.map(() => false)}
            unreadableAt={props.unreadableAt}
            refused={refused}
            readOnly={disabled}
            onText={(position, text) => onEntry({ ...entry, texts: entry.texts.map((each, index) => (index === position ? text : each)) })}
          />
        </div>
      );
    case 'element_reference':
      return (
        <ElementReferencePicker
          description={entry.description}
          elements={props.candidates ?? entry.description.candidates}
          kinds={props.kinds}
          value={entry.chosen}
          disabled={disabled}
          refused={refused}
          onChoose={(name) => onEntry({ ...entry, chosen: name })}
        />
      );
    case 'token':
      return (
        <TokenChoiceSelect
          label={titleText(property.title)}
          description={entry.description}
          value={entry.chosen}
          disabled={disabled}
          refused={refused}
          onChoose={(token) => onEntry({ ...entry, chosen: token })}
        />
      );
    case 'reference_number_rows':
      return (
        <ReferenceNumberTable
          description={entry.description}
          entry={entry.rows}
          kinds={props.kinds}
          disabled={disabled}
          unreadableAt={props.unreadableAt}
          refused={refused}
          onChange={(rows) => onEntry({ ...entry, rows })}
        />
      );
    case curveValueKind:
      return (
        <EditableCurveTable
          label={titleText(property.title)}
          rowFields={entry.rowFields}
          titles={entry.rowFieldTitles}
          entry={entry.rows}
          changed={() => false}
          unreadableAt={props.unreadableAt}
          refused={refused}
          readOnly={disabled}
          onCellText={(row, column, text) => onEntry({ ...entry, rows: withCellText(entry.rows, row, column, text) })}
          onAddRow={() => onEntry({ ...entry, rows: withRowAdded(entry.rows, entry.rowFields) })}
          onRemoveRow={(row) => onEntry({ ...entry, rows: withRowRemoved(entry.rows, row) })}
        />
      );
  }
}
