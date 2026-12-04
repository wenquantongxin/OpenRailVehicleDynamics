import { useEffect, useRef, useState } from 'react';
import { treeHasSubject } from '../service/find_model_tree_rows.ts';
import { elementKey, sameSubject, type LocatedMessage, type PropertySubject, type VisualPart } from '../service/vehicle_modeling_service_protocol.ts';
import { checkStatus, type SessionState } from '../session/vehicle_editing_session.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { CheckMessageList } from './CheckMessageList.tsx';
import { CollapsibleMessageGroup } from './CollapsibleMessageGroup.tsx';
import { DockedPanelTitleStrip } from './DockedPanelTitleStrip.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { openChoiceInSentence } from './open_choice_and_edited_project_wording.ts';
import { WrappableElementName } from './WrappableElementName.tsx';

const statusNames = {
  passed: { en: 'Check passed', zh: '检查通过' },
  failed: { en: 'Check failed', zh: '检查未通过' },
  not_checked: { en: 'Not checked', zh: '未检查' },
};

export function ServiceMessagesPanel(props: {
  state: SessionState;
  partsWithoutBody: VisualPart[];
  onShowRefusal: (subject: PropertySubject, property: string | null) => void;
}) {
  const { state } = props;
  const [open, setOpen] = useState(false);
  const disclosure = useRef<HTMLDivElement>(null);
  const trigger = useRef<HTMLButtonElement>(null);
  useEffect(() => {
    if (!open) return;
    const closeOutside = (event: PointerEvent) => {
      if (!disclosure.current?.contains(event.target as Node)) setOpen(false);
    };
    document.addEventListener('pointerdown', closeOutside);
    return () => document.removeEventListener('pointerdown', closeOutside);
  }, [open]);

  const report = state.check?.report;
  const checkRefusals = report?.refusals ?? [];
  const warnings = report?.warnings ?? [];
  const recent = state.commandRefusal;
  const repeatsCheck = recent && checkRefusals.some((entry) => entry.message === recent.message && entry.property === recent.property
    && (entry.subject === recent.subject || sameSubject(entry.subject, recent.subject)));
  const extraRefusal = recent && !repeatsCheck ? recent : null;
  const refusalCount = checkRefusals.length + Number(extraRefusal !== null);
  const showLocation = (subject: PropertySubject, property: string | null) => {
    setOpen(false);
    props.onShowRefusal(subject, property);
  };
  const messageList = (level: 'refusals' | 'warnings', messages: readonly LocatedMessage[]) => <CheckMessageList
    level={level} messages={messages} tree={state.modelTree ?? []} kinds={state.elementKinds} onShow={showLocation} />;
  const status = checkStatus(state);
  const panel = open && (
    <section className="panel messages-panel" id="service-messages" aria-label="Messages 消息">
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
        {extraRefusal && <section className="message-group">
          <h3 className="group-title failed">Action refused <span className="zh">操作被拒绝</span></h3>
          {extraRefusal.subject && !treeHasSubject(state.modelTree, extraRefusal.subject)
            ? <p className="message">{extraRefusal.message}</p>
            : messageList('refusals', [extraRefusal])}
        </section>}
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
        {report && (
          <>
            {checkRefusals.length > 0 && (
              <section className="message-group">
                <h3 className="group-title failed">
                  Check refusals <span className="zh">检查未通过的原因</span> <span className="count">{checkRefusals.length}</span>
                </h3>
                {messageList('refusals', checkRefusals)}
              </section>
            )}
            {warnings.length > 0 && messageList('warnings', warnings)}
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
  return (
    <div className="message-disclosure" ref={disclosure}
      onBlur={(event) => { if (event.relatedTarget && !event.currentTarget.contains(event.relatedTarget)) setOpen(false); }}
      onKeyDown={(event) => {
        if (event.key === 'Escape' && open) { setOpen(false); trigger.current?.focus(); }
      }}>
      <button type="button" className={`check-chip ${state.failure ? 'failed' : status}`} ref={trigger} aria-controls="service-messages"
        aria-expanded={open} title="Messages 消息" onClick={() => setOpen(!open)}>
        <span className="dot" /><BilingualTitleText title={state.failure ? { en: 'Session stopped', zh: '会话已停止' } : statusNames[status]} />
        {refusalCount > 0 && <span className="refusal-count" aria-label={`Refusals 拒绝 ${refusalCount}`}>{refusalCount}</span>}
        {warnings.length > 0 && <span className="warning-count" aria-label={`Warnings 提醒 ${warnings.length}`}>{warnings.length}</span>}
        <span className={`chevron ${open ? 'open' : ''}`} aria-hidden="true" />
      </button>
      {panel}
    </div>
  );
}
