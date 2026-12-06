import type { AttachmentDescription, ElementKindDescription, ElementReference } from '../service/vehicle_modeling_service_protocol.ts';
import { formProperties, type FormEntries, type FormEntry } from './element_creation_form_rules.ts';
import { ElementCreationPropertyInput } from './ElementCreationPropertyInput.tsx';
import { FieldRefusalMessage } from './FieldRefusalMessage.tsx';
import { PropertyHeading } from './PropertyHeading.tsx';
import { UnreadableNumberMessage } from './UnreadableNumberMessage.tsx';

// The fields of the joint a body is to hang on, as its kind asks for them: its
// name, its ends and its other properties, empty where nothing is carried
// over. The attachment supplies the choices for its two ends.

export function JointFormFields(props: {
  /** The joint kind as its fields ask for it. */
  jointKind: ElementKindDescription;
  description: AttachmentDescription;
  entries: FormEntries;
  /** A new body's own end is implicit. */
  bodyEndChoices?: readonly ElementReference[];
  otherEndChoices: readonly ElementReference[];
  kinds: readonly ElementKindDescription[];
  disabled: boolean;
  unreadable: { property: string; at: number } | null;
  /** A refusal shown at the field it names. */
  refusal: { property: string; message: string } | null;
  onEntry: (property: string, entry: FormEntry) => void;
}) {
  const ends = {
    [props.description.bodyEndProperty]: props.bodyEndChoices,
    [props.description.otherEndProperty]: props.otherEndChoices,
  };
  return (
    <div className="joint-fields">
      {formProperties(props.jointKind).map((property) => (
        <div className="property" data-property={property.name} key={property.name}>
          <PropertyHeading title={property.title} />
          <ElementCreationPropertyInput
            property={property}
            entry={props.entries[property.name]!}
            candidates={ends[property.name]}
            kinds={props.kinds}
            disabled={props.disabled}
            unreadableAt={props.unreadable?.property === property.name ? props.unreadable.at : null}
            refused={props.refusal?.property === property.name}
            onEntry={(entry) => props.onEntry(property.name, entry)}
          />
          {props.unreadable?.property === property.name && <UnreadableNumberMessage />}
          {props.refusal?.property === property.name && <FieldRefusalMessage message={props.refusal.message} />}
        </div>
      ))}
    </div>
  );
}
