import { useRef, useState, type ReactNode } from 'react';
import { createPortal } from 'react-dom';

import type { TimeCurve, TimeValueDescription } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { CenteredModalDialog } from './CenteredModalDialog.tsx';
import { EditableCurveTable } from './EditableCurveTable.tsx';
import { TimeCurvePreview, type PreviewRequest } from './TimeCurvePreview.tsx';
import { FieldRefusalMessage } from './FieldRefusalMessage.tsx';
import { numberFromText } from './decimal_number_text_reading.ts';
import {
  type TimeInputError, curveEntryOf, pastedRows, readTimeRows, timeFields, withCellText, withRowAdded, withRowRemoved,
} from './editable_curve_table_rules.ts';

export function TimeCurveSummary({ description, curve }: { description: TimeValueDescription; curve: TimeCurve }) {
  const { points } = curve;
  return <div className="time-curve-summary">
    <BilingualTitleText title={description.choiceTitles[curve.interpolation]!} />
    <div>{points.length} rows <span className="zh">{points.length} 行</span></div>
    {points.length > 0 && <div><BilingualTitleText title={description.timeTitle} /> {points[0]!.time_seconds} – {points.at(-1)!.time_seconds}</div>}
  </div>;
}

interface EditorProps {
  description: TimeValueDescription;
  elementName?: string;
  input: string | TimeCurve;
  disabled: boolean;
  refusal?: { message: string; messageZh?: string } | null;
  onDismissRefusal?: () => void;
  onApply: (value: number | TimeCurve) => Promise<boolean>;
}

export function TimeValueEditor(props: EditorProps & { children: ReactNode }) {
  const [open, setOpen] = useState(false);
  const button = useRef<HTMLButtonElement>(null);
  return <div className="time-value">
    {typeof props.input === 'string' ? props.children :
      <TimeCurveSummary description={props.description} curve={props.input} />}
    <button type="button" className="chip" disabled={props.disabled} ref={button}
      onClick={() => setOpen(true)}>Edit time curve <span className="zh">编辑时间曲线</span></button>
    {open && createPortal(<TimeValueDialog {...props} close={() => {
      setOpen(false);
      requestAnimationFrame(() => button.current?.focus({ preventScroll: true }));
    }} />, document.body)}
  </div>;
}

// Keep both drafts until the dialog closes. Only Apply can write to the project or creation form.
function TimeValueDialog({ description, elementName, input, refusal, onDismissRefusal, onApply, close }: EditorProps & { close: () => void }) {
  const curve = typeof input === 'string' ? null : input;
  const [mode, setMode] = useState(curve?.interpolation ?? '');
  const [typed, setTyped] = useState<string>();
  const constant = typed ?? (typeof input === 'string' ? input : '');
  const [original] = useState(() => curveEntryOf(curve?.points ?? [], timeFields));
  const [rows, setRows] = useState(original);
  const [preview, setPreview] = useState<PreviewRequest | null>(() => curve && { value: curve, range: null });
  const start = numberFromText(rows[0]?.[0] ?? '');
  const end = numberFromText(rows.at(-1)?.[0] ?? '');
  const [paste, setPaste] = useState<string | null>(null);
  const [error, setError] = useState<TimeInputError | null>(null);
  const [confirm, setConfirm] = useState(false);
  const [busy, setBusy] = useState(false);
  const label = titleText(description.title);
  const clearError = () => {
    setError(null);
    setConfirm(false);
    if (refusal) onDismissRefusal?.();
  };
  function editRows(next: typeof rows) {
    clearError();
    setPreview(null);
    setRows(next);
  }
  function readDraft(): TimeCurve | null {
    const read = readTimeRows(rows);
    if ('message' in read) {
      setError(read);
      return null;
    }
    return { interpolation: mode, points: read.points };
  }
  const cancel = () => {
    if (busy) return;
    clearError();
    close();
  };
  function replaceRows() {
    const entry = pastedRows(paste!);
    const read = readTimeRows(entry);
    if ('message' in read) return setError(read);
    editRows(entry);
    setPaste(null);
  }
  async function apply() {
    let value: number | TimeCurve;
    if (mode === '') {
      const number = numberFromText(constant);
      if (number === null) return setError({ message: 'Enter a finite number', messageZh: '请填写有限数', at: 0 });
      if (curve && !confirm) return setConfirm(true);
      if (typeof input === 'string' && number === numberFromText(input)) return close();
      value = number;
    } else {
      const draft = readDraft();
      if (!draft) return;
      if (curve?.interpolation === mode && curve.points.length === draft.points.length &&
        curve.points.every((point, i) => point.time_seconds === draft.points[i]!.time_seconds && point.value === draft.points[i]!.value))
        return close();
      value = draft;
    }
    setBusy(true);
    try {
      if (await onApply(value)) close();
      else setPreview(null);
    } finally {
      setBusy(false);
    }
  }

  return <CenteredModalDialog en="Edit time curve" zh="编辑时间曲线" className="time-dialog" onDismiss={cancel}>
    <div className="dialog-body">
      <div className="time-tools">
        <strong><BilingualTitleText title={description.title} /></strong>
        <select aria-label="Input type · 输入方式" value={mode} disabled={busy || paste !== null}
          onChange={(event) => { clearError(); setPreview(null); setMode(event.target.value); }}>
          <option value="">{titleText(description.constantTitle)}</option>
          {description.choices.map((word) => <option key={word} value={word}>{titleText(description.choiceTitles[word]!)}</option>)}
        </select>
      </div>
      {mode === '' ? <div className="text-field">
        <input type="text" inputMode="decimal" aria-label={label} readOnly={busy} value={constant}
          aria-invalid={error !== null} onChange={(event) => { clearError(); setTyped(event.target.value); }} />
        {description.derivativeTitle && numberFromText(constant) !== null &&
          <span><BilingualTitleText title={description.derivativeTitle} /> 0</span>}
      </div> : <div className={description.derivativeTitle ? 'time-columns' : 'time-columns single-plot'}>
        <div className="time-cells">
          {paste !== null ? <>
            <label className="dialog-field">
              Paste two tab-separated columns, without headers <span className="zh">粘贴制表符分隔的两列，不含表头</span>
              <textarea autoFocus rows={10} value={paste} spellCheck={false}
                onChange={(event) => { clearError(); setPaste(event.target.value); }} />
            </label>
            <div className="time-tools">
              <button type="button" className="chip" onClick={replaceRows}>Replace rows <span className="zh">替换整表</span></button>
              <button type="button" className="chip" onClick={() => { clearError(); setPaste(null); }}>Back <span className="zh">返回表格</span></button>
            </div>
          </> : <>
            <div className="time-tools">
              <button type="button" className="chip" disabled={busy} onClick={async () => {
                clearError();
                const text = rows.map((row) => row.join('\t')).join('\n');
                try { await navigator.clipboard.writeText(text); }
                catch { setPaste(text); }
              }}>Copy table <span className="zh">复制整表</span></button>
              <button type="button" className="chip" disabled={busy}
                onClick={() => { clearError(); setPaste(''); }}>Paste table <span className="zh">粘贴整表</span></button>
            </div>
            <EditableCurveTable numbered label={label} rowFields={timeFields}
              titles={{ time_seconds: description.timeTitle, value: description.title }}
              entry={rows} changed={(i, j) => rows[i]![j] !== original[i]?.[j]}
              unreadableAt={error?.at ?? null} refused={false} readOnly={busy}
              onCellText={(i, j, text) => editRows(withCellText(rows, i, j, text))}
              onAddRow={() => editRows(withRowAdded(rows, timeFields))}
              onRemoveRow={(i) => editRows(withRowRemoved(rows, i))} />
          </>}
        </div>
        <TimeCurvePreview description={description} elementName={elementName} request={preview} disabled={busy || paste !== null}
          extent={start !== null && end !== null && start < end ? [start, end] : null}
          invalidate={() => setPreview(null)}
          draw={(range) => {
            clearError();
            const value = readDraft();
            if (value) setPreview({ value, range });
          }} />
      </div>}
      {error ? <FieldRefusalMessage message={`${elementName || label} · ${description.name} · ${error.message}`} messageZh={error.messageZh} />
        : refusal && <FieldRefusalMessage {...refusal} />}
      {confirm && <strong>Replace the entire table with this number? <span className="zh">确认用这个数替换整张表？</span></strong>}
      <div className="time-tools">
        <button type="button" className="chip" disabled={busy} onClick={cancel}>Cancel <span className="zh">取消</span></button>
        <button type="button" className={confirm ? 'chip danger' : 'chip primary'} disabled={busy || paste !== null}
          onClick={() => void apply()}>
          {confirm ? 'Confirm replacement' : 'Apply'} <span className="zh">{confirm ? '确认替换' : '应用'}</span>
        </button>
      </div>
    </div>
  </CenteredModalDialog>;
}
