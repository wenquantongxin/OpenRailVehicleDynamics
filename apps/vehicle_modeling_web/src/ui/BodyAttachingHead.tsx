import type { AttachmentDescription, ElementReference, ModelTreeNode } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { WrappableElementName } from './WrappableElementName.tsx';

// The attachment being edited and its body. A tree row also gives its title
// and asks which body to attach before one is chosen.

export function BodyAttachingHead(props: { description: AttachmentDescription; fromRow: ModelTreeNode | null; body: ElementReference | null }) {
  return (
    <div className="selection-head creation-head">
      <div className="selection-title">
        <span className="selection-kind">
          <BilingualTitleText title={props.description.title} />
          {props.fromRow?.title != null && (
            <span className="creation-row">
              <BilingualTitleText title={props.fromRow.title} />
            </span>
          )}
        </span>
        {props.body !== null ? (
          <span className="selection-name">
            <WrappableElementName name={props.body.name} />
          </span>
        ) : (
          <span className="creation-kind">
            Choose what to attach <span className="zh">选择挂接对象</span>
          </span>
        )}
      </div>
    </div>
  );
}
