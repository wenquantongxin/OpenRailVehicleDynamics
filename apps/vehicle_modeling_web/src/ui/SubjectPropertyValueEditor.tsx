import { curveValueKind, type ElementKindDescription, type ElementReference, type PropertyReading, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import type { EditRefusal, SetProperty } from '../session/vehicle_editing_session.ts';
import { titleText } from './BilingualTitleText.tsx';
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
  /** The outline's elements, which a reference may name. */
  elements: readonly ElementReference[];
  /** The kinds' descriptions, whose titles name the kinds a reference may name. */
  kinds: readonly ElementKindDescription[];
  refusal: EditRefusal | null;
  /** The field takes no input: the element's rename is on its way. */
  frozen: boolean;
  onCommit: SetProperty;
  onClearOverride: (component?: number) => void;
  onDismissRefusal: () => void;
}

function OverrideSource({ overridden, restore }: { overridden: boolean; restore: () => void }) {
  return <div className="override-source">
    <span>{overridden ? 'Overridden 本实例覆盖' : 'Inherited 继承'}</span>
    {overridden && <button type="button" className="chip" onClick={restore}>Use inherited value 恢复继承值</button>}
  </div>;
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
  if (property.overridden && property.valueKind === 'vector3') {
    return <div className="component-overrides">
      {property.overridden.map((overridden, index) => {
        const title = property.componentTitles[index];
        const label = title ? titleText(title) : `[${index}]`;
        return <div key={index} data-component={index}>
          <span className="coordinate-caption">{label}</span>
          <NumberAndVectorPropertyEditor {...typing} label={`${typing.label} ${label}`} current={[property.value?.[index] ?? null]}
            refusal={props.refusal?.component === index ? props.refusal : null} frozen={frozen} allowReentry={!overridden || props.allowReentry}
            onCommit={(subject, key, value) => props.onCommit(subject, key, value, index)} />
          <OverrideSource overridden={overridden} restore={() => props.onClearOverride(index)} />
        </div>;
      })}
    </div>;
  }
  const source = property.overridden && <OverrideSource overridden={property.overridden[0]!} restore={() => props.onClearOverride()} />;
  switch (property.valueKind) {
    case 'number':
      return <><NumberAndVectorPropertyEditor {...typing} frozen={frozen} current={[property.value]}
        allowReentry={props.allowReentry || property.overridden?.[0] === false} />{source}</>;
    case 'vector3':
      return <NumberAndVectorPropertyEditor {...typing} frozen={frozen} componentTitles={property.componentTitles} current={property.value ?? [null, null, null]} allowReentry={props.allowReentry} />;
    case 'element_name':
    case 'text':
      return <TextPropertyEditor {...typing} frozen={frozen} current={property.value ?? ''} />;
    case 'element_reference':
      return <ElementReferencePropertyEditor {...committing} frozen={frozen} description={property} value={property.value} elements={props.elements} kinds={props.kinds} />;
    case 'token':
      return <TokenPropertyEditor {...committing} frozen={frozen} propertyName={property.name} label={titleText(property.title)} choices={property.choices} titles={property.choiceTitles} value={property.value} />;
    case curveValueKind:
      return <CurvePropertyEditor {...typing} frozen={frozen} rowFields={property.rowFields} titles={property.rowFieldTitles} current={property.value ?? []} />;
    case 'rotation':
      return <><RotationAnglesPropertyEditor {...typing} allowReentry={property.overridden?.[0] === false} frozen={frozen} current={property.value} />{source}</>;
  }
}
