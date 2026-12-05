import { ActionRefusal } from './ActionRefusal.tsx';
import type { ReactNode } from 'react';
import type { SessionState } from '../session/vehicle_editing_session.ts';
import { openChoiceName } from './open_choice_and_edited_project_wording.ts';

function HistoryArrow({ redo = false }: { redo?: boolean }) {
  return (
    <svg className="history-arrow" viewBox="0 0 24 24" fill="none" stroke="currentColor"
      strokeWidth="2" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">
      <path transform={redo ? 'translate(24 0) scale(-1 1)' : undefined}
        d="M20 17a8 8 0 0 0-13-8l-3 3m0-7v7h7" />
    </svg>
  );
}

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
  const file = state.sourceFile ?? state.vehicleProjectFile?.name;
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
      <button type="button" className="chip" onClick={props.onReturn}>Back to modelling <span className="zh">返回建模</span></button>
    </header>
  );
  return (
    <header className="top-bar">
      {brand}
      <div className="top-vehicle">
        <div className="file-actions">
          <button type="button" className="chip" disabled={!opened || busy || state.choosingWhatToOpen} onClick={props.onShowOpenChoices}>
            <span className="en">New / Open</span>
            <span className="zh">新建/打开</span>
          </button>
          <button type="button" className="chip primary" disabled={!opened || busy} onClick={props.onSave} title="Ctrl+S">
            <span className="en">Save</span>
            <span className="zh">保存</span>
          </button>
          <ActionRefusal refusal={state.commandRefusal} source="save_vehicle_project" />
          {!state.modelOnly && <button type="button" className="chip" disabled={!opened || busy} onClick={props.onSaveAs}>
            <span className="en">Save as</span>
            <span className="zh">另存为</span>
          </button>}
        </div>
        {opened && (
          <span className="meta edited-project">
            <span className="k">
              {file ? 'Project' : 'New project'} <span className="zh">{file ? '工程' : '新工程'}</span>
            </span>
            <span className="v">
              <span className="edited-name">{file ?? state.outline?.vehicleName}</span>
              {state.hasUnsavedChanges && (
                <span className="unsaved-mark" role="status">
                  <span className="dot" />
                  <span className="en">Unsaved changes</span>
                  <span className="zh">未保存的更改</span>
                </span>
              )}
            </span>
          </span>
        )}
        {state.opening !== null && (
          <span className="opening-chip" role="status">
            <span className="en">Opening {openChoiceName(state.opening)}</span>
            <span className="zh">正在打开 {openChoiceName(state.opening)}</span>
          </span>
        )}
      </div>
      <button type="button" className="chip" onClick={props.onShowResults}>Results <span className="zh">结果</span></button>
      {props.jobs}
      <div className="top-session">
        <div className="history">
          <button type="button" className="chip" disabled={!state.canUndo || busy} onClick={props.onUndo} title="Ctrl+Z">
            <HistoryArrow />
            <span className="en">Undo</span>
            <span className="zh">撤销</span>
          </button>
          <ActionRefusal refusal={state.commandRefusal} source="undo" />
          <button type="button" className="chip" disabled={!state.canRedo || busy} onClick={props.onRedo} title="Ctrl+Shift+Z · Ctrl+Y">
            <HistoryArrow redo />
            <span className="en">Redo</span>
            <span className="zh">重做</span>
          </button>
          <ActionRefusal refusal={state.commandRefusal} source="redo" />
        </div>
        {(!state.modelOnly || state.failure) && props.messages}
        {opened && (
          <span className="meta">
            <span className="k">
              Revision <span className="zh">修订</span>
            </span>
            <span className="v">{state.revision}</span>
          </span>
        )}
      </div>
    </header>
  );
}
