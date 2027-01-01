import { TimeValueEditor } from './TimeValueEditor.tsx';
import { curveValueKind, subjectElement, type ElementKindDescription, type PropertyReading, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import type { EditRefusal, SetProperty } from '../session/vehicle_editing_session.ts';
import { titleText } from './BilingualTitleText.tsx';
import { ReferenceNumberPropertyEditor } from './ReferenceNumberPropertyEditor.tsx';
import { CurvePropertyEditor } from './CurvePropertyEditor.tsx';
import { ElementReferencePropertyEditor } from './ElementReferencePropertyEditor.tsx';
import { NumberAndVectorPropertyEditor } from './NumberAndVectorPropertyEditor.tsx';
import { ReadOnlyPropertyValue } from './ReadOnlyPropertyValue.tsx';
import { RotationAnglesPropertyEditor } from './RotationAnglesPropertyEditor.tsx';
import { TextPropertyEditor } from './TextPropertyEditor.tsx';
import { TokenPropertyEditor } from './TokenPropertyEditor.tsx';

/** One property of the selected subject, as its row and its editor are given it. */
export interface SubjectPropertyRowProps {
  subject: PropertySubject;
  property: PropertyReading;
  allowReentry: boolean;
  /** The kinds' descriptions, whose titles name the kinds a reference may name. */
  kinds: readonly ElementKindDescription[];
  refusal: EditRefusal | null;
  /** The field takes no input: the element's rename is on its way. */
  frozen: boolean;
  onCommit: SetProperty;
  onDismissRefusal: () => void;
}

/**
 * The property's value in the editor of its value kind when it is editable;
 * otherwise only shown. A number the subject holds no
 * value for yet is entered in an empty field.
 */
export function SubjectPropertyValueEditor(props: SubjectPropertyRowProps) {
  const { property } = props;
  const committing = { subject: props.subject, refusal: props.refusal, onCommit: props.onCommit };
  const typing = { ...committing, propertyName: property.name, label: titleText(property.title), onDismissRefusal: props.onDismissRefusal };
  const { frozen } = props;
  if (!property.editable) return <ReadOnlyPropertyValue property={property} />;
  switch (property.valueKind) {
    case 'time_value': {
      const value = property.value;
      const refusedNumber = typeof props.refusal?.value === 'number';
      return <TimeValueEditor description={property} elementName={subjectElement(props.subject)?.name}
        input={typeof value === 'number' ? String(value) : value}
        disabled={frozen} refusal={refusedNumber ? null : props.refusal}
        onDismissRefusal={props.onDismissRefusal}
        onApply={(next) => props.onCommit(props.subject, property.name,
          typeof value !== 'number' && typeof next === 'number' ? { constant_value: next } : next)}>
        {typeof value === 'number' && <NumberAndVectorPropertyEditor {...typing} frozen={frozen}
          refusal={refusedNumber ? props.refusal : null} current={[value]} allowReentry={props.allowReentry} />}
      </TimeValueEditor>;
    }
    case 'number':
      return <NumberAndVectorPropertyEditor {...typing} frozen={frozen} current={[property.value]}
        allowReentry={props.allowReentry} />;
    case 'vector3':
      return <NumberAndVectorPropertyEditor {...typing} frozen={frozen} componentTitles={property.componentTitles} current={property.value ?? [null, null, null]} allowReentry={props.allowReentry} />;
    case 'element_name':
    case 'text':
      return <TextPropertyEditor {...typing} frozen={frozen} current={property.value ?? ''} />;
    case 'element_reference':
      return <ElementReferencePropertyEditor {...committing} frozen={frozen} description={property} value={property.value} elements={property.candidates} kinds={props.kinds} />;
    case 'token':
      return <TokenPropertyEditor {...committing} frozen={frozen} propertyName={property.name} label={titleText(property.title)} description={property} value={property.value} />;
    case 'reference_number_rows':
      // Undo or redo can replace this table while a refused draft is still on screen.
      return <ReferenceNumberPropertyEditor key={JSON.stringify(property.value)}
        {...committing} frozen={frozen} property={property} kinds={props.kinds}
        onDismissRefusal={props.onDismissRefusal} />;
    case curveValueKind:
      return <CurvePropertyEditor {...typing} frozen={frozen} rowFields={property.rowFields} titles={property.rowFieldTitles} current={property.value ?? []} />;
    case 'rotation':
      return <RotationAnglesPropertyEditor {...typing} frozen={frozen} current={property.value} />;
  }
}
