import { useState, type ReactNode } from 'react';

import type { FileFolder } from '../service/project_job.ts';
import { CenteredModalDialog } from './CenteredModalDialog.tsx';
import { IconButton } from './IconButton.tsx';
import { RunPath } from './RunDetails.tsx';
import { ToolbarIcon } from './ToolbarIcon.tsx';

export function FolderNavigation({ location, navigate }: { location: FileFolder; navigate: (folder: string) => void }) {
  const { root, folder, folders } = location;
  const parent = folder?.split('/').slice(0, -1).join('/') ?? '';
  return <div className="folder-browser">
    <div className="folder-location">
      {folder !== '' && <IconButton icon="home" en="Projects root" zh="工程根目录" onClick={() => navigate('')} />}
      {folder && <IconButton icon="up" en="Up one level" zh="上一级" onClick={() => navigate(parent)} />}
      <details className="project-directory" key={root}>
        <summary>Folder <span className="zh">文件夹</span> <code className="projects-folder">
          {folder || root.split(/[\\/]/).filter(Boolean).at(-1) || root}
        </code></summary>
        <RunPath path={root} />
      </details>
      {folder === null && <span className="folder-readonly">External · Read only <span className="zh">域外只读</span></span>}
    </div>
    {folders.length > 0 && <div className="subfolders">
      {folders.map(name => <button type="button" key={name} onClick={() => navigate(folder ? folder + '/' + name : name)}>
        <ToolbarIcon name="open" />{name}
      </button>)}
    </div>}
  </div>;
}

export function DeleteDialog({ en, zh, children, cancel, confirm }: {
  en: string; zh: string; children: ReactNode; cancel: () => void; confirm: () => Promise<void>;
}) {
  const [busy, setBusy] = useState(false);
  return <CenteredModalDialog className="delete-dialog" en={en} zh={zh} onDismiss={() => { if (!busy) cancel(); }}>
    <div className="dialog-body">
      {children}
      <div className="form-buttons">
        <button type="button" className="chip" disabled={busy} onClick={cancel}>Cancel <span className="zh">取消</span></button>
        <button type="button" className="chip danger" disabled={busy} onClick={() => {
          setBusy(true);
          void confirm().finally(cancel);
        }}>Delete permanently <span className="zh">永久删除</span></button>
      </div>
    </div>
  </CenteredModalDialog>;
}
