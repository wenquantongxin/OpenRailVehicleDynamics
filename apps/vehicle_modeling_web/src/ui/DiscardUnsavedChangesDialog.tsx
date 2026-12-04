import { useEffect, useRef } from 'react';

import { CenteredModalDialog } from './CenteredModalDialog.tsx';
import type { BilingualText } from './open_choice_and_edited_project_wording.ts';

// The question before opening something else while the project has unsaved
// changes: they are lost if it is opened. Keeping on editing has the focus,
// and Escape answers with it.

export function DiscardUnsavedChangesDialog(props: { edited: BilingualText; chosen: BilingualText; onDiscard: () => void; onKeepEditing: () => void }) {
  const keep = useRef<HTMLButtonElement>(null);
  useEffect(() => {
    keep.current?.focus();
  }, []);
  return (
    <CenteredModalDialog en="Unsaved changes" zh="未保存的更改" className="discard-dialog" onDismiss={props.onKeepEditing}>
      <div className="dialog-body">
        <p className="removal-question">
          Opening {props.chosen.en} will discard the changes to {props.edited.en}.
          <span className="zh">打开{props.chosen.zh}将丢弃{props.edited.zh}的未保存更改。</span>
        </p>
        <div className="form-buttons">
          <button type="button" className="chip danger" onClick={props.onDiscard}>
            <span className="en">Discard the changes and open</span>
            <span className="zh">放弃更改并打开</span>
          </button>
          <button type="button" className="chip" ref={keep} onClick={props.onKeepEditing}>
            <span className="en">Keep editing</span>
            <span className="zh">继续编辑</span>
          </button>
        </div>
      </div>
    </CenteredModalDialog>
  );
}

/** Leaving a shared definition offers to save its draft or discard just that document's changes. */
export function LeaveDefinitionDialog(props: { name: string; onSave: () => void; onDiscard: () => void; onKeepEditing: () => void }) {
  return (
    <CenteredModalDialog en="Leave definition" zh="离开定义" className="leave-definition-dialog" onDismiss={props.onKeepEditing}>
      <div className="dialog-body">
        <p className="removal-question">
          Save changes to <b>{props.name}</b> before returning?
          <span className="zh">返回上层前，是否保存对 {props.name} 的修改？</span>
        </p>
        <div className="form-buttons">
          <button type="button" className="chip primary" onClick={props.onSave}>Save and return <span className="zh">保存并返回</span></button>
          <button type="button" className="chip danger" onClick={props.onDiscard}>Discard and return <span className="zh">放弃并返回</span></button>
          <button type="button" className="chip" autoFocus onClick={props.onKeepEditing}>Keep editing <span className="zh">继续编辑</span></button>
        </div>
      </div>
    </CenteredModalDialog>
  );
}
