import { useEffect, useRef } from 'react';

import { sameElement, sameSubject, subjectElement, subjectKey, type ElementKindDescription, type InvalidOverride, type ElementReference, type PropertyReading, type PropertySubject, type Refusal } from '../service/vehicle_modeling_service_protocol.ts';
import type { EditRefusal, SetProperty } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { PropertySections } from './PropertySections.tsx';
import { SubjectPropertyRow } from './SubjectPropertyRow.tsx';

// The selected subject's properties, in the service's order and in the
// sections their descriptions state, each in the editor of its value kind. A
// refused edit is shown at its property. While an element's rename is on its
// way its other properties take no input: an edit made meanwhile would be sent
// under the name the rename replaces.

/** Asks the list to focus one property's field once it shows that subject. */
export interface PropertyFocusRequest {
  subject: PropertySubject;
  property: string | null;
  serial: number;
}

export function SubjectPropertyList(props: {
  selection: PropertySubject;
  properties: PropertyReading[];
  /** The outline's elements, which a reference may name. */
  elements: readonly ElementReference[];
  /** The kinds' descriptions, whose titles name the kinds a reference may name. */
  kinds: readonly ElementKindDescription[];
  editRefusal: EditRefusal | null;
  checkRefusals: readonly Refusal[];
  /** The element whose rename is on its way, if any. */
  renaming: ElementReference | null;
  focusRequest: PropertyFocusRequest | null;
  onCommit: SetProperty;
  onClearOverride: (subject: PropertySubject, property: string, component?: number) => void;
  invalidOverrides: readonly InvalidOverride[];
  onClearInvalid: (target: InvalidOverride) => void;
  onDismissRefusal: () => void;
}) {
  const { selection, editRefusal, focusRequest } = props;
  const beingRenamed = sameElement(props.renaming, subjectElement(selection));
  const refusedFields = new Set(props.checkRefusals.filter((refusal) => sameSubject(refusal.subject, selection)).map((refusal) => refusal.property));
  // A read-only value can depend on an editable value on the same subject.
  const readOnlyFieldRefused = props.properties.some((field) => !field.editable && refusedFields.has(field.name));
  const canClearInvalid = props.properties.some((field) => field.valueKind === 'element_name' && field.editable);
  const body = useRef<HTMLDivElement>(null);
  const focusedSerial = useRef(0);

  useEffect(() => {
    if (focusRequest?.property == null || focusRequest.serial === focusedSerial.current || !sameSubject(focusRequest.subject, selection)) return;
    const row = body.current?.querySelector<HTMLElement>(`[data-property="${CSS.escape(focusRequest.property)}"]`);
    if (!row) return;
    const target = row.querySelector<HTMLInputElement | HTMLSelectElement>('input, select') ?? row;
    if (target === row) row.tabIndex = -1;
    focusedSerial.current = focusRequest.serial;
    target.focus();
    if (target instanceof HTMLInputElement) target.select();
  }, [focusRequest, selection, props.properties]);

  return (
    <div className="property-list" ref={body}>
      <PropertySections properties={props.properties}>
        {(property) => (
          <SubjectPropertyRow
            key={`${subjectKey(selection)}/${property.name}`}
            subject={selection}
            property={property}
            allowReentry={readOnlyFieldRefused || refusedFields.has(property.name)}
            elements={props.elements}
            kinds={props.kinds}
            refusal={editRefusal !== null && sameSubject(editRefusal.subject, selection) && editRefusal.property === property.name ? editRefusal : null}
            frozen={beingRenamed && property.valueKind !== 'element_name'}
            onCommit={props.onCommit}
            onClearOverride={(component) => props.onClearOverride(selection, property.name, component)}
            onDismissRefusal={props.onDismissRefusal}
          />
        )}
      </PropertySections>
      {props.invalidOverrides.length > 0 && <section className="property read-only" data-property="initial_values">
        <h3 className="property-section-title">Unresolved overrides 失效的覆盖</h3>
        {props.invalidOverrides.map((entry) => <div className="invalid-override" key={JSON.stringify([entry.kind, entry.target])}>
          <span>{entry.target} <small><BilingualTitleText title={elementKindTitle(props.kinds, entry.kind)} /></small></span>
          {canClearInvalid && <button type="button" className="chip" onClick={() => props.onClearInvalid(entry)}>Clear override 清除覆盖</button>}
        </div>)}
      </section>}
    </div>
  );
}
