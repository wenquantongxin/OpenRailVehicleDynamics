import type { ReactNode } from 'react';

import type { PropertyDescription } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { propertySections } from './property_section_rules.ts';

export function PropertySections<T extends PropertyDescription>(props: {
  properties: readonly T[];
  children: (property: T) => ReactNode;
}) {
  return propertySections(props.properties).map((section) => (
    <section className="property-section" key={section.properties[0]!.name}>
      {section.title && (
        <h3 className="property-section-title">
          <BilingualTitleText title={section.title} />
        </h3>
      )}
      {section.properties.map(props.children)}
    </section>
  ));
}
