import { PropertyHeading } from './PropertyHeading.tsx';
import { SubjectPropertyValueEditor, type SubjectPropertyRowProps } from './SubjectPropertyValueEditor.tsx';

export function SubjectPropertyRow(props: SubjectPropertyRowProps) {
  const { property } = props;
  return (
    <div className={`property ${property.editable ? 'editable' : 'read-only'}`} data-property={property.name}>
      <PropertyHeading title={property.title} readOnly={!property.editable} />
      <SubjectPropertyValueEditor {...props} />
    </div>
  );
}
