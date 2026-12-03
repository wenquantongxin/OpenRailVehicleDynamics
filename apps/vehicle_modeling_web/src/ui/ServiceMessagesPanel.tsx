import type { ReactNode } from 'react';
import { rowPathOfSubject } from '../service/find_model_tree_rows.ts';
import { elementKey, subjectElement, type PropertySubject, type VisualPart } from '../service/vehicle_modeling_service_protocol.ts';
import type { SessionState } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { CollapsibleMessageGroup } from './CollapsibleMessageGroup.tsx';
import { DockedPanelTitleStrip } from './DockedPanelTitleStrip.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { openChoiceInSentence } from './open_choice_and_edited_project_wording.ts';
import { WrappableElementName } from './WrappableElementName.tsx';

// The latest check (refusals, warnings and scope), refused edits and commands, removed
// elements and visual parts without a body. Check messages carry the kernel's
// wording. Besides, two notices of the session's
// own: a link the page was opened with that was not followed because a
// session was open, and a visual definition the view cannot draw from.

export function ServiceMessagesPanel(props: {
  state: SessionState;
  /** Visual definition parts whose body the drawing does not have. */
  partsWithoutBody: VisualPart[];
  checkRefusals: ReactNode;
  checkWarnings: ReactNode;
  onShowRefusal: (subject: PropertySubject, property: string | null) => void;
}) {
  const { state } = props;
  const report = state.check?.report ?? null;
  const { editRefusal } = state;
  const refusedElement = subjectElement(editRefusal?.subject ?? null);
  const refusedSettingsTitle = editRefusal === null || refusedElement !== null ? null : (rowPathOfSubject(state.modelTree ?? [], editRefusal.subject)?.at(-1)?.title ?? null);
  return (
    <section className="panel messages-panel" aria-label="Messages">
      <DockedPanelTitleStrip en="Messages" zh="消息" detail={state.check && state.check.revision !== state.revision ? `Checked revision · 检查修订 ${state.check.revision}` : undefined} />
      <div className="messages">
        {state.failure !== null && (
          <div className="message failure" role="alert">
            <b>
              Session stopped <span className="zh">会话已停止</span>
            </b>
            <span>{state.failure}</span>
            <span className="hint">
              Restart the modelling server and reload the page. <span className="zh">请重启建模服务器并刷新页面。</span>
            </span>
          </div>
        )}
        {state.commandRefusal !== null && (
          <div className="message refused" role="alert">
            <b>
              Refused <span className="zh">被拒绝</span>
            </b>
            <span>{state.commandRefusal.message}</span>
          </div>
        )}
        {state.linkNotFollowed !== null && (
          <div className="message notice" role="status">
            <b>
              Project resumed <span className="zh">已恢复打开的工程</span>
            </b>
            <span>
              To open {openChoiceInSentence(state.linkNotFollowed).en}, choose New / Open.
            </span>
            <span className="zh">如需打开{openChoiceInSentence(state.linkNotFollowed).zh}，请选择「新建/打开」。</span>
          </div>
        )}
        {state.visualGeometry?.problems.map((problem, index) => (
          <div className="message notice" role="status" key={index}>
            <b>Visual geometry <span className="zh">显示几何</span></b>
            <span>{problem}</span>
          </div>
        ))}
        {state.removedElements !== null && (
          <section className="message-group">
            <h3 className="group-title">
              Removed <span className="zh">已删除</span> <span className="count">{state.removedElements.length}</span>
            </h3>
            <p className="removal-summary">
              {state.removedElements.map((element) => (
                <span key={elementKey(element)} className="removed-element">
                  <span className="link-kind">{elementKindTitle(state.elementKinds, element.kind).en}</span> <WrappableElementName name={element.name} />
                </span>
              ))}
            </p>
          </section>
        )}
        {editRefusal !== null && (
          <button type="button" className="message refused" onClick={() => props.onShowRefusal(editRefusal.subject, editRefusal.property)}>
            <b>
              Edit refused <span className="zh">修改被拒绝</span>
            </b>
            <span className="refused-target">
              {refusedElement !== null && <WrappableElementName name={refusedElement.name} />}
              {refusedSettingsTitle !== null && <BilingualTitleText title={refusedSettingsTitle} />}
              {editRefusal.title && <> · <BilingualTitleText title={editRefusal.title} /></>}
            </span>
            <span>{editRefusal.message}</span>
          </button>
        )}
        {report !== null && (
          <>
            {props.checkRefusals && (
              <section className="message-group">
                <h3 className="group-title failed">
                  Check refusals <span className="zh">检查未通过的原因</span> <span className="count">{report.refusals.length}</span>
                </h3>
                {props.checkRefusals}
              </section>
            )}
            {props.checkWarnings}
            <CollapsibleMessageGroup en="Check scope" zh="检查范围" count={report.coverageStatements.length}>
              <ul className="coverage">
                {report.coverageStatements.map((statement, index) => (
                  <li key={index}>{statement}</li>
                ))}
              </ul>
            </CollapsibleMessageGroup>
          </>
        )}
        {props.partsWithoutBody.length > 0 && (
          <CollapsibleMessageGroup en="Visual parts without a drawn body" zh="外形部件无对应刚体" count={props.partsWithoutBody.length}>
            <ul className="parts-without-body">
              {props.partsWithoutBody.map((part) => (
                <li key={part.element.name}>
                  <WrappableElementName name={part.element.name} /> <span className="part-body">on {part.body.name}</span>
                </li>
              ))}
            </ul>
          </CollapsibleMessageGroup>
        )}
      </div>
    </section>
  );
}
