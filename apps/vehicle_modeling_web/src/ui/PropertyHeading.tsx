import type { BilingualTitle } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';

export function PropertyHeading({ title, readOnly = false }: { title: BilingualTitle; readOnly?: boolean }) {
  return (
    <div className="property-head">
      <span className="property-name">
        <BilingualTitleText title={title} />
      </span>
      {readOnly && (
        <span className="property-read-only">Read-only <span className="zh">只读</span></span>
      )}
    </div>
  );
}
