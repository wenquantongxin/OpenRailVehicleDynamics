import { rowPathOfSubject } from '../service/find_model_tree_rows.ts';
import { subjectElement, type ElementKindDescription, type ModelTreeNode, type PropertySubject, type Refusal } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { WrappableElementName } from './WrappableElementName.tsx';

export function CheckRefusalList(props: {
  refusals: readonly Refusal[];
  tree: readonly ModelTreeNode[];
  kinds: readonly ElementKindDescription[];
  onShow: (subject: PropertySubject, property: string | null) => void;
}) {
  return (
    <ul className="check-refusals">
      {props.refusals.map(({ subject, property, message }, index) => {
        if (subject === null) return <li key={index} className="message">{message}</li>;
        const element = subjectElement(subject);
        const title = element !== null
          ? elementKindTitle(props.kinds, element.kind)
          : rowPathOfSubject(props.tree, subject)?.at(-1)?.title;
        return (
          <li key={index}>
            <button type="button" className="message refused" onClick={() => props.onShow(subject, property)}>
              <b>
                {title && <BilingualTitleText title={title} />}
                {element && <> <WrappableElementName name={element.name} /></>}
              </b>
              <span>{message}</span>
            </button>
          </li>
        );
      })}
    </ul>
  );
}
