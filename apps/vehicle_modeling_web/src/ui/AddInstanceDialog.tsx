import { useState, type FormEvent } from 'react';
import type { DefinitionChoices, DefinitionReference, Refusal } from '../service/vehicle_modeling_service_protocol.ts';
import { CenteredModalDialog } from './CenteredModalDialog.tsx';

export function AddInstanceDialog(props: {
  choices: DefinitionChoices & { owner: string };
  onAdd: (name: string, definition: DefinitionReference) => Promise<Refusal | null>;
  onCancel: () => void;
}) {
  const { projects, library, owner } = props.choices;
  const [source, setSource] = useState(projects.length ? 'project' : library.length ? 'library' : 'file');
  const [pending, setPending] = useState(false);
  const [reason, setReason] = useState<string | null>(null);
  async function submit(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    const fields = new FormData(event.currentTarget);
    const path = String(fields.get('definition'));
    setPending(true);
    try {
      const refusal = await props.onAdd(String(fields.get('name')), source === 'library' ? { data_file: path } : { file: path });
      setReason(refusal?.message ?? null);
    } finally {
      setPending(false);
    }
  }
  return (
    <CenteredModalDialog en="Add instance" zh="添加实例" className="command-form-dialog" onDismiss={() => { if (!pending) props.onCancel(); }}>
      <form onSubmit={submit}>
        {owner && <p className="form-note">In 所属层 · {owner}</p>}
        <label>Name 名称<input name="name" required autoFocus /></label>
        <label>Source 来源
          <select className="token-select" value={source} onChange={(e) => { setSource(e.target.value); setReason(null); }}>
            <option value="project" disabled={!projects.length}>My projects 我的工程</option>
            <option value="library" disabled={!library.length}>Library definitions 库定义</option>
            <option value="file">Server file path 服务端文件路径</option>
          </select>
        </label>
        <label>Definition 定义
          {source === 'file' ? <input name="definition" required /> :
            <select className="token-select" key={source} name="definition" required>
              {source === 'library' ? library.map(({ name, data_file }) => <option key={data_file} value={data_file}>{name}</option>)
                : projects.map(({ name, file }) => <option key={file} value={file}>{name}</option>)}
            </select>}
        </label>
        {reason && <p className="field-message refused" role="alert">{reason}</p>}
        <footer>
          <button type="submit" disabled={pending}>Add 添加</button>
          <button type="button" disabled={pending} onClick={props.onCancel}>Cancel 取消</button>
        </footer>
      </form>
    </CenteredModalDialog>
  );
}
