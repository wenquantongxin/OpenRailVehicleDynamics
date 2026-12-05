import type { ElementReference, PropertyDescription } from '../service/vehicle_modeling_service_protocol.ts';

// What a reference field offers, apart from its component so that the rule
// can be tested without a page: the outline's elements of the kinds the
// property may name, filtered by what is typed, and none where the property is
// optional. A vehicle has well over a hundred frames, so typing narrows them.

export type ReferenceDescription = Extract<PropertyDescription, { valueKind: 'element_reference' }>;

/** Names in a reference field are relative to the model that declares it. */
export function elementsInModel(elements: readonly ElementReference[], owner: string): readonly ElementReference[] {
  if (!owner) return elements;
  const prefix = owner + '/';
  return elements.filter((element) => element.name.startsWith(prefix))
    .map((element) => ({ ...element, name: element.name.slice(prefix.length) }));
}

/**
 * The choices for a filter text, in outline order; null stands for naming
 * none. None comes first, and only while nothing is typed, so that what is
 * typed always leads to an element.
 */
export function referenceChoices(elements: readonly ElementReference[], description: ReferenceDescription, filter: string): (ElementReference | null)[] {
  const needle = filter.trim().toLowerCase();
  const named = elements.filter((element) =>
    description.referencedKinds.includes(element.kind) &&
    (description.includeDescendants || !element.name.includes('/')) &&
    element.name.toLowerCase().includes(needle));
  return description.optional && needle === '' ? [null, ...named] : named;
}

/** Whether a choice needs its kind beside its name: where the property may name more than one kind. */
export function choicesShowKind(description: ReferenceDescription): boolean {
  return description.referencedKinds.length > 1;
}
