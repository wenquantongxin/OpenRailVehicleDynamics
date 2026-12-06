import type { ElementReference, PropertyDescription } from '../service/vehicle_modeling_service_protocol.ts';

// Searching the candidates in the order the service supplied for this field.

export type ReferenceDescription = Extract<PropertyDescription, { valueKind: 'element_reference' }>;

export function referenceText(element: ElementReference): string {
  return element.title ? `${element.title.en} ${element.title.zh}` : element.name;
}

export function referenceMatches(element: ElementReference, needle: string): boolean {
  return element.name.toLowerCase().includes(needle) || (element.title !== undefined && referenceText(element).toLowerCase().includes(needle));
}

/**
 * The choices for a filter text, in service order; null stands for naming
 * none. None comes first, and only while nothing is typed, so that what is
 * typed always leads to an element.
 */
export function referenceChoices(elements: readonly ElementReference[], description: ReferenceDescription, filter: string): (ElementReference | null)[] {
  const needle = filter.trim().toLowerCase();
  const named = elements.filter((element) => referenceMatches(element, needle));
  return description.optional && needle === '' ? [null, ...named] : named;
}

/** Whether a choice needs its kind beside its name: where the property may name more than one kind. */
export function choicesShowKind(description: ReferenceDescription): boolean {
  return description.referencedKinds.length > 1;
}
