import { useState, type FormEvent } from 'react';

import type { CommandAction, CommandFormField } from '../service/vehicle_modeling_service_protocol.ts';
import type { AppliedCommand, SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { ChoiceSelect } from './TokenChoiceSelect.tsx';

export type ApplySettingsAction = (command: string, args: Record<string, unknown>) => Promise<AppliedCommand | null>;

async function readFields(fields: readonly CommandFormField[], values: FormData) {
  const args: Record<string, unknown> = {};
  for (const field of fields) {
    if (field.kind === 'text' || field.kind === 'number') {
      const text = values.get(field.name);
      if (text !== '') args[field.name] = field.kind === 'number' ? Number(text) : text;
    } else {
      const files = values.getAll(field.name).filter((file): file is File => file instanceof File && file.name !== '');
      if (files.length) {
        const uploads = await Promise.all(files.map(async (file) => ({ name: file.name, text: await file.text() })));
        args[field.name] = field.kind === 'file' ? uploads[0] : uploads;
      }
    }
  }
  return args;
}

/** Applies one of the selected settings' actions and keeps its inputs until the service accepts it. */
export function SettingsActions(props: {
  actions: readonly CommandAction[];
  revision: number;
  refusal: SessionState['commandRefusal'];
  onApply: ApplySettingsAction;
}) {
  const [command, setCommand] = useState<string>();
  const [choice, setChoice] = useState<string>();
  const [busy, setBusy] = useState(false);
  const [receipt, setReceipt] = useState<AppliedCommand & { detail: string } | null>(null);
  const action = props.actions.length === 1 ? props.actions[0] : props.actions.find((item) => item.command === command);

  async function submit(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    if (!action) return;
    const form = event.currentTarget;
    const values = new FormData(form);
    setBusy(true);
    setReceipt(null);
    try {
      const args = 'fields' in action ? await readFields(action.fields, values) : { [action.parameter]: choice };
      const applied = await props.onApply(action.command, args);
      if (applied === null) return;
      const first = values.values().next().value;
      const detail = 'fields' in action ? (first instanceof File ? first.name : first)
        : action.options.find((option) => option.value === choice)?.label;
      setReceipt({ ...applied, detail: detail ?? titleText(action.title) });
      form.reset();
      setChoice(undefined);
    } finally {
      setBusy(false);
    }
  }

  return <fieldset className="settings-actions" disabled={busy}>
    {props.actions.length > 1 && <label>
      <span>Action 操作</span>
      <ChoiceSelect label="Action 操作" options={props.actions.map((item) => ({ value: item.command, label: titleText(item.title) }))}
        value={command} onChoose={(next) => { setCommand(next); setChoice(undefined); setReceipt(null); }} />
    </label>}
    {action && <form key={action.command} data-command={action.command} onSubmit={submit}>
      {'fields' in action && action.note && <p className="form-note"><BilingualTitleText title={action.note} /></p>}
      {'fields' in action ? action.fields.map((field) => (
        <label key={field.name} className="text-field">
          <span><BilingualTitleText title={field.title} />{!field.required && <small> · Optional 选填</small>}</span>
          <input name={field.name} required={field.required} type={field.kind === 'files' ? 'file' : field.kind}
            step={field.kind === 'number' ? 'any' : undefined} accept={field.accept || undefined} multiple={field.kind === 'files'} />
        </label>
      )) : <label>
        {props.actions.length === 1 && <span><BilingualTitleText title={action.title} /></span>}
        <ChoiceSelect label={titleText(action.title)} options={action.options} value={choice} onChoose={setChoice} />
      </label>}
      <button type="submit" className="chip" disabled={!('fields' in action) && choice === undefined}>Apply 应用</button>
      <ActionRefusal refusal={props.refusal} source={action.command} />
      {receipt?.revision === props.revision && <div className="action-receipt" role="status">
        <p>Applied 已应用 · {receipt.detail}</p>
        {receipt.report.map((line) => <p key={line.title.en}><BilingualTitleText title={line.title} /> {line.text}</p>)}
      </div>}
      {'fields' in action && action.keeps.length > 0 && <div className="action-keeps">
        <p>Elements with kept preloads 保持预载荷的元件 · {action.keeps.length}</p>
        <ul>{action.keeps.map((kept) => <li key={kept}>{kept}</li>)}</ul>
      </div>}
    </form>}
  </fieldset>;
}
