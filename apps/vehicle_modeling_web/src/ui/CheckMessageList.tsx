import { rowPathOfSubject } from '../service/find_model_tree_rows.ts';
import { subjectElement, type ElementKindDescription, type LocatedMessage, type ModelTreeNode, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { WrappableElementName } from './WrappableElementName.tsx';

export function CheckMessageList(props: {
  level: 'refusals' | 'warnings';
  messages: readonly LocatedMessage[];
  tree: readonly ModelTreeNode[];
  kinds: readonly ElementKindDescription[];
  onShow: (subject: PropertySubject, property: string | null) => void;
}) {
  const warning = props.level === 'warnings';
  return (
    <ul className={`check-${props.level}`}>
      {props.messages.map(({ subject, property, message }, index) => {
        const reason = warning ? <>Warning <span lang="zh">提醒</span> · {message}</> : message;
        if (subject === null) return <li key={index} className={warning ? 'check-warning' : 'message'}>{reason}</li>;
        const element = subjectElement(subject);
        const title = !warning && (element !== null
          ? elementKindTitle(props.kinds, element.kind)
          : rowPathOfSubject(props.tree, subject)?.at(-1)?.title);
        return (
          <li key={index}>
            <button type="button" className={warning ? 'check-warning' : 'message refused'} onClick={() => props.onShow(subject, property)}>
              {!warning && (
                <b>
                  {title && <BilingualTitleText title={title} />}
                  {element && <> <WrappableElementName name={element.name} /></>}
                </b>
              )}
              <span>{reason}</span>
            </button>
          </li>
        );
      })}
    </ul>
  );
}
