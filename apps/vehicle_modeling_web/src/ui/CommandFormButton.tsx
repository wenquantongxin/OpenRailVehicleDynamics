import { useState, type FormEvent } from 'react';
import type { BilingualTitle, CommandForm } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { CenteredModalDialog } from './CenteredModalDialog.tsx';

export function CommandFormButton({ title, form, onAction }: {
  title: BilingualTitle; form: CommandForm; onAction: (command: string, args: Record<string, unknown>) => void;
}) {
  const [open, setOpen] = useState(false);
  const [reading, setReading] = useState(false);
  const [error, setError] = useState('');
  const submit = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    const values = new FormData(event.currentTarget);
    const args: Record<string, unknown> = {};
    setReading(true);
    try {
      for (const field of form.fields) {
        if (field.kind === 'text') {
          const text = values.get(field.name);
          if (text !== '') args[field.name] = text;
        } else {
          const files = values.getAll(field.name).filter((file): file is File => file instanceof File && file.name !== '');
          if (files.length) {
            const uploads = await Promise.all(files.map(async (file) => ({ name: file.name, text: await file.text() })));
            args[field.name] = field.kind === 'file' ? uploads[0] : uploads;
          }
        }
      }
      onAction(form.command, args);
      setOpen(false);
    } catch (problem) { setError(String(problem)); }
    finally { setReading(false); }
  };
  return <>
    <button type="button" className="row-label" onClick={() => { setError(''); setOpen(true); }}><BilingualTitleText title={title} /></button>
    {open && <CenteredModalDialog {...title} className="command-form-dialog" onDismiss={() => { if (!reading) setOpen(false); }}>
      <form onSubmit={submit}>
        {form.fields.map((field) => <label key={field.name}><span><BilingualTitleText title={field.title} />{!field.required && <small> · Optional 选填</small>}</span>
          <input name={field.name} required={field.required} type={field.kind === 'text' ? 'text' : 'file'}
            accept={field.accept || undefined} multiple={field.kind === 'files'} />
        </label>)}
        {error && <p role="alert">{error}</p>}
        <footer><button disabled={reading}>Apply 应用</button><button type="button" disabled={reading} onClick={() => setOpen(false)}>Cancel 取消</button></footer>
      </form>
    </CenteredModalDialog>}
  </>;
}
