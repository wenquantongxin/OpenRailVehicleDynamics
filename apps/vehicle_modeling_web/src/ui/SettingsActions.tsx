import { useState, type FormEvent } from 'react';

import type { CommandAction, CommandFormField } from '../service/vehicle_modeling_service_protocol.ts';
import type { AppliedCommand, SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { NoteMark } from './NoteMark.tsx';
import { ChoiceSelect } from './TokenChoiceSelect.tsx';

export type ApplySettingsAction = (command: string, args: Record<string, unknown>) => Promise<AppliedCommand | null>;

async function readFields(fields: readonly CommandFormField[], values: FormData) {
  const args: Record<string, unknown> = {};
  for (const field of fields) {
    if (field.kind === 'text' || field.kind === 'number') {
      const text = values.get(field.name);
      if (text !== '') args[field.name] = field.kind === 'number' ? Number(text) : text;
    } else if (field.kind === 'choices') {
      args[field.name] = values.getAll(field.name);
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

interface ActionContext {
  revision: number;
  refusal: SessionState['commandRefusal'];
  onApply: ApplySettingsAction;
}

/** Applies one action and keeps its inputs until the service accepts it. A preview keeps them too. */
function SettingsActionForm(props: ActionContext & {
  action: CommandAction;
  /** Whether the list of actions above names it. */
  listed: boolean;
  onBusy: (busy: boolean) => void;
}) {
  const { action, listed } = props;
  const [choice, setChoice] = useState<string>();
  const [receipt, setReceipt] = useState<AppliedCommand & { detail: string | undefined; previewed: boolean } | null>(null);
  const previews = 'fields' in action && action.previews;

  async function submit(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    const form = event.currentTarget;
    const values = new FormData(form);
    const previewed = previews && (event.nativeEvent as SubmitEvent).submitter?.dataset.preview !== undefined;
    props.onBusy(true);
    setReceipt(null);
    try {
      const args = 'fields' in action ? await readFields(action.fields, values) : { [action.parameter]: choice };
      const applied = await props.onApply(action.command, previews ? { ...args, preview: previewed } : args);
      if (applied === null) return;
      const first = values.values().next().value;
      const detail = !('fields' in action) ? action.options.find((option) => option.value === choice)?.label
        : action.fields[0]?.kind === 'choices' ? undefined : first instanceof File ? first.name : first;
      setReceipt({ ...applied, detail, previewed });
      if (previewed) return;
      form.reset();
      setChoice(undefined);
    } finally {
      props.onBusy(false);
    }
  }

  return <form data-command={action.command} onSubmit={submit} onChange={() => receipt?.previewed && setReceipt(null)}>
    {previews && !listed && <span><BilingualTitleText title={action.title} /></span>}
    {'fields' in action ? action.fields.map((field) => field.kind === 'choices' ? field.options.length > 0 && (
      <fieldset key={field.name} className="choices-field">
        <legend><BilingualTitleText title={field.title} /></legend>
        {field.options.map((option) => (
          <label key={option.value}><input type="checkbox" name={field.name} value={option.value} /><span>{option.label}</span></label>
        ))}
      </fieldset>
    ) : (
      <label key={field.name} className="text-field">
        <span><BilingualTitleText title={field.title} />{!field.required && <small> · Optional 选填</small>}</span>
        <input name={field.name} required={field.required} type={field.kind === 'files' ? 'file' : field.kind}
          step={field.kind === 'number' ? 'any' : undefined} accept={field.accept || undefined} multiple={field.kind === 'files'} />
      </label>
    )) : <label>
      {!listed && <span><BilingualTitleText title={action.title} /></span>}
      <ChoiceSelect label={titleText(action.title)} options={action.options} value={choice} onChoose={setChoice} />
    </label>}
    <div className="action-apply">
      {previews && <button type="submit" className="chip" data-preview>Preview 预览</button>}
      <button type="submit" className="chip" disabled={!('fields' in action) && choice === undefined}>
        {'fields' in action && !listed && !previews ? <BilingualTitleText title={action.title} /> : 'Apply 应用'}
      </button>
      {'fields' in action && action.note && <NoteMark note={action.note} />}
    </div>
    <ActionRefusal refusal={props.refusal} source={action.command} />
    {receipt?.revision === props.revision && <div className="action-receipt" role="status">
      <p>{receipt.previewed ? 'Preview, nothing changed yet 预览，尚未改动' : 'Applied 已应用'}{receipt.detail && ` · ${receipt.detail}`}</p>
      {receipt.report.map((line) => <p key={line.title.en}><BilingualTitleText title={line.title} /> {line.text}</p>)}
    </div>}
    {'fields' in action && action.keeps.length > 0 && <div className="action-keeps">
      <p>Elements with kept preloads 保持预载荷的元件 · {action.keeps.length}</p>
      <ul>{action.keeps.map((kept) => <li key={kept}>{kept}</li>)}</ul>
    </div>}
  </form>;
}

const takesInput = (action: CommandAction) => !('fields' in action) || action.fields.length > 0;

/** The selected settings' actions: each that takes no input has its button, and the others share one form. */
export function SettingsActions({ actions, ...context }: ActionContext & { actions: readonly CommandAction[] }) {
  const [command, setCommand] = useState<string>();
  const [busy, setBusy] = useState(false);
  const filledIn = actions.filter(takesInput);
  const listed = filledIn.length > 1;
  const chosen = listed ? filledIn.find((item) => item.command === command) : filledIn[0];
  return <fieldset className="settings-actions" disabled={busy}>
    {actions.filter((action) => !takesInput(action)).map((action) =>
      <SettingsActionForm key={action.command} action={action} listed={false} onBusy={setBusy} {...context} />)}
    {listed && <label>
      <span>Action 操作</span>
      <ChoiceSelect label="Action 操作" options={filledIn.map((item) => ({ value: item.command, label: titleText(item.title) }))}
        value={command} onChoose={setCommand} />
    </label>}
    {chosen && <SettingsActionForm key={chosen.command} action={chosen} listed={listed} onBusy={setBusy} {...context} />}
  </fieldset>;
}
