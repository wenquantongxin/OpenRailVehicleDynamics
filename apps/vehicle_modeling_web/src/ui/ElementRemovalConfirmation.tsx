import { useEffect, useId, useRef } from 'react';

import type { ElementKindDescription } from '../service/vehicle_modeling_service_protocol.ts';
import type { PendingRemoval } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { ElementsRemovedWithElementList } from './ElementsRemovedWithElementList.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { kindTitleInASentence } from './kind_title_in_a_sentence.ts';

export function ElementRemovalConfirmation(props: { removal: PendingRemoval; kinds: readonly ElementKindDescription[]; onConfirm: () => void; onCancel: () => void }) {
  const { removedElements, note } = props.removal;
  const element = 'element' in props.removal ? props.removal.element : null;
  const total = removedElements.length + Number(element === null);
  const alone = total === 1;
  const kindTitle = element ? elementKindTitle(props.kinds, element.kind) : { en: 'Instance', zh: '实例' };
  const cancel = useRef<HTMLButtonElement>(null);
  const questionId = useId();
  useEffect(() => {
    cancel.current?.focus({ preventScroll: true });
  }, []);
  return (
    <section
      className="removal-confirmation"
      role="alertdialog"
      aria-labelledby={questionId}
      onKeyDown={(event) => {
        if (event.key === 'Escape') props.onCancel();
      }}
    >
      <div id={questionId} className="removal-what">
        {alone ? (
          <p className="removal-question">
            Remove this {kindTitleInASentence(kindTitle)}? <span className="zh">删除此{kindTitle.zh}？</span>
          </p>
        ) : element === null ? (
          <>
            <p className="removal-question">Remove this instance and its linked elements? <span className="zh">删除此实例及其关联元素？</span></p>
            <ul className="removed-list">{removedElements.map((each) => <li key={`${each.kind}:${each.name}`}>
              <BilingualTitleText title={elementKindTitle(props.kinds, each.kind)} /> <span className="removed-name">{each.name}</span>
            </li>)}</ul>
          </>
        ) : (
          <ElementsRemovedWithElementList element={element} removedElements={removedElements} kinds={props.kinds} />
        )}
        {note && <p><BilingualTitleText title={note} /></p>}
      </div>
      <div className="form-buttons">
        <button type="button" className="chip danger" onClick={props.onConfirm}>
          <span className="en">{alone ? 'Remove' : `Remove all ${total}`}</span>
          <span className="zh">{alone ? '删除' : '全部删除'}</span>
        </button>
        <button type="button" className="chip" ref={cancel} onClick={props.onCancel}>
          <span className="en">Cancel</span>
          <span className="zh">取消</span>
        </button>
      </div>
    </section>
  );
}
