import type { ReactNode } from 'react';
import type { SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { IconButton } from './IconButton.tsx';
import { openChoiceName } from './open_choice_and_edited_project_wording.ts';

export function VehicleModelingTopBar(props: {
  state: SessionState;
  jobs: ReactNode;
  messages: ReactNode;
  onShowOpenChoices: () => void;
  onShowResults: () => void;
  onReturn?: () => void;
  onSave: () => void;
  onSaveAs: () => void;
  onUndo: () => void;
  onRedo: () => void;
}) {
  const { state } = props;
  const opened = state.vehicle !== null;
  const busy = state.opening !== null || state.failure !== null;
  const brand = (
    <div className="brand">
      <div className="tile">
        <span className="slashes">
          <i />
          <i />
          <i />
        </span>
        <span>ORVD</span>
      </div>
      <h1 className="title">
        {props.onReturn ? 'Results' : 'Multibody modelling'}
        <span className="slash">/</span>
        <span className="zh">{props.onReturn ? '结果' : '多体建模'}</span>
      </h1>
    </div>
  );
  if (props.onReturn) return (
    <header className="top-bar">
      {brand}
      <div className="toolbar-group"><IconButton icon="back" en="Back to modelling" zh="返回建模" onClick={props.onReturn} /></div>
    </header>
  );
  return (
    <header className="top-bar">
      {brand}
      <div className="top-vehicle">
        <div className="toolbar-group file-actions">
          <IconButton icon="open" en="New / Open" zh="新建/打开" disabled={!opened || busy || state.choosingWhatToOpen} onClick={props.onShowOpenChoices} />
          <IconButton icon="save" en="Save" zh="保存" shortcuts={['Control+S']} className="primary" disabled={!opened || busy} onClick={props.onSave} />
          <ActionRefusal refusal={state.commandRefusal} source="save_vehicle_project" />
          {!state.modelOnly && <IconButton icon="saveAs" en="Save as" zh="另存为" disabled={!opened || busy} onClick={props.onSaveAs} />}
          <IconButton icon="results" en="Computation history" zh="计算记录" disabled={state.opening !== null} onClick={props.onShowResults} />
        </div>
        {state.opening !== null && (
          <span className="opening-chip" role="status">
            <span className="en">Opening {openChoiceName(state.opening)}</span>
            <span className="zh">正在打开 {openChoiceName(state.opening)}</span>
          </span>
        )}
      </div>
      {props.jobs}
      <div className="top-session">
        <div className="toolbar-group history">
          <IconButton icon="undo" en="Undo" zh="撤销" shortcuts={['Control+Z']} disabled={!state.canUndo || busy} onClick={props.onUndo} />
          <ActionRefusal refusal={state.commandRefusal} source="undo" />
          <IconButton icon="redo" en="Redo" zh="重做" shortcuts={['Control+Shift+Z', 'Control+Y']} disabled={!state.canRedo || busy} onClick={props.onRedo} />
          <ActionRefusal refusal={state.commandRefusal} source="redo" />
        </div>
        {(!state.modelOnly || state.failure) && props.messages}
      </div>
    </header>
  );
}
