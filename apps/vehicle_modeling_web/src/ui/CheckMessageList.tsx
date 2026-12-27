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
      {props.messages.map(({ subject, property, message, messageZh }, index) => {
        const reason = warning ? <>Warning <span lang="zh">提醒</span> · {message}</> : message;
        const reasonZh = messageZh && <span className="reason-zh" lang="zh">{messageZh}</span>;
        if (subject === null) return <li key={index} className={warning ? 'check-warning' : 'message'}>{reason}{reasonZh}</li>;
        const element = subjectElement(subject);
        const row = rowPathOfSubject(props.tree, subject)?.at(-1);
        const title = element ? elementKindTitle(props.kinds, element.kind) : row?.title;
        const location = (
          <b>
            {title && <BilingualTitleText title={title} />}
            {element && <> <WrappableElementName name={element.name} /></>}
            {!row && property && <> · <code>{property}</code></>}
          </b>
        );
        const className = warning ? 'check-warning' : 'message refused';
        if (!row) return <li key={index} className={className}>{location} <span>{reason}</span>{reasonZh}</li>;
        return (
          <li key={index}>
            <button type="button" className={className} onClick={() => props.onShow(subject, property)}>
              {!warning && location}
              <span>{reason}</span>
              {reasonZh}
            </button>
          </li>
        );
      })}
    </ul>
  );
}
