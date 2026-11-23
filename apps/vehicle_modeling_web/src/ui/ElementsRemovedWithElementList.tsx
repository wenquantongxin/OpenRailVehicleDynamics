import { elementKey, sameElement, type ElementKindDescription, type ElementReference } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { kindTitleInASentence } from './kind_title_in_a_sentence.ts';
import { WrappableElementName } from './WrappableElementName.tsx';

export function ElementsRemovedWithElementList(props: { element: ElementReference; removedElements: readonly ElementReference[]; kinds: readonly ElementKindDescription[] }) {
  const { element, removedElements, kinds } = props;
  const others = removedElements.length - 1;
  const kindTitle = elementKindTitle(kinds, element.kind);
  return (
    <>
      <p className="removal-question">
        Removing this {kindTitleInASentence(kindTitle)} will also remove {others} linked {others === 1 ? 'element' : 'elements'}.
        <span className="zh">删除此{kindTitle.zh}也会删除 {others} 个关联元素。</span>
      </p>
      <ul className="removed-list">
        {removedElements.map((each) => (
          <li key={elementKey(each)} className={sameElement(each, element) ? 'removed-itself' : ''}>
            <span className="removed-kind">
              <BilingualTitleText title={elementKindTitle(kinds, each.kind)} />
            </span>
            <span className="removed-name">
              <WrappableElementName name={each.name} />
            </span>
          </li>
        ))}
      </ul>
    </>
  );
}
