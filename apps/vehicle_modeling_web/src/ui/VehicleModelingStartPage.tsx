import { useState } from 'react';
import { projectSuffix } from '../service/project_job.ts';
import type { ProjectStartingPoint } from '../service/fetch_project_starting_points.ts';
import { openChoiceSource, type OpenChoice, type SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { CenteredModalDialog } from './CenteredModalDialog.tsx';
import { startingPointsByCategory } from './group_project_starting_points_by_category.ts';
import { IconButton } from './IconButton.tsx';
import { DeleteDialog, FolderNavigation } from './ProjectFiles.tsx';
import { RunPath } from './RunDetails.tsx';
import { ToolbarIcon } from './ToolbarIcon.tsx';
import { Tooltip } from './Tooltip.tsx';

export function VehicleModelingStartPage(props: {
  startingPoints: ProjectStartingPoint[] | null;
  /** The projects of the folder, sorted by the service; null until listed. */
  vehicleProjects: string[] | null;
  folder: SessionState['projectFolder'];
  onBrowse: (folder: string) => void;
  onDelete: (folder: string, name: string) => Promise<void>;
  /** Why something cannot be offered. */
  problem: string | null;
  refusal: SessionState['commandRefusal'];
  /** The name of what the session edits, when the page is shown over it; null when nothing is open. */
  shownOver: string | null;
  onOpen: (choice: OpenChoice) => void;
  onLeave: () => void;
}) {
  const [file, setFile] = useState('');
  const [filter, setFilter] = useState<string | null>(null);
  const [details, setDetails] = useState<ProjectStartingPoint | null>(null);
  const choice: OpenChoice = { source: 'file', name: file };
  const folder = props.folder;
  const [deleting, setDeleting] = useState<{ folder: string; name: string; path: string } | null>(null);
  const groups = startingPointsByCategory(props.startingPoints ?? []);

  return (
    <section className="open-card" aria-label="New or open">
      {props.problem !== null && <p className="open-problem">{props.problem}</p>}
      <div className="open-columns">
        <section className="new-project">
          <div className="open-heading">
            <h2>New project <span className="zh">新建工程</span></h2>
            {props.shownOver !== null && (
              <button type="button" className="chip back-button" onClick={props.onLeave}>
                <ToolbarIcon name="back" />
                <span className="en">Back to {props.shownOver}</span>
                <span className="zh">返回当前工程</span>
              </button>
            )}
          </div>
          <div className="category-filters" role="group" aria-label="Category 分类">
            <button type="button" aria-pressed={filter === null} onClick={() => setFilter(null)}>
              All <span className="zh">全部</span> <span className="category-count">{props.startingPoints?.length ?? 0}</span>
            </button>
            {groups.map(({ category, startingPoints }) => (
              <button type="button" key={titleText(category)} aria-pressed={filter === titleText(category)}
                onClick={() => setFilter(titleText(category))}>
                <BilingualTitleText title={category} /><span className="category-count">{startingPoints.length}</span>
              </button>
            ))}
          </div>
          <div className="starting-points" key={filter}>
            {props.startingPoints?.length === 0 && (
              <p className="open-empty">
                No starting points available. <span className="zh">暂无可用的工程起点。</span>
              </p>
            )}
            {groups.map(({ category, startingPoints }) => (filter === null || filter === titleText(category)) && (
              <section className="open-category" key={titleText(category)}>
                <h3 className="open-category-title"><BilingualTitleText title={category} /></h3>
                <div className="open-choices">
                  {startingPoints.map(point => {
                    const start: OpenChoice = { source: 'starting_point', startingPoint: point };
                    return (
                      <div key={point.name} className="template-choice">
                        <Tooltip text={`${point.description.en}\n${point.description.zh}\n${point.name}`}>{trigger =>
                          <button type="button" {...trigger} className="open-choice" onClick={() => props.onOpen(start)}>
                            <img src={`/starting-points/${point.thumbnail}`} alt="" onError={event => { event.currentTarget.hidden = true; }} />
                            <span className="choice-title"><BilingualTitleText title={point.title} /></span>
                            {/^[A-Z][A-Z0-9]+$/.test(point.name) && <span className="choice-tag">{point.name}</span>}
                          </button>}
                        </Tooltip>
                        <button type="button" className="icon-button choice-info" aria-label="Details 说明"
                          aria-description={titleText(point.title)} aria-haspopup="dialog" onClick={() => setDetails(point)}>
                          <ToolbarIcon name="info" />
                        </button>
                        <ActionRefusal refusal={props.refusal} source={openChoiceSource(start)} />
                      </div>
                    );
                  })}
                </div>
              </section>
            ))}
          </div>
        </section>
        <section className="vehicle-projects">
          <h2>Your projects <span className="zh">我的工程</span></h2>
          {folder && <FolderNavigation location={folder} navigate={props.onBrowse} />}
          <ActionRefusal refusal={props.refusal} source="delete_project" />
          {props.vehicleProjects?.length === 0 && (
            <p className="open-empty">
              No saved projects. <span className="zh">暂无已保存的工程。</span>
            </p>
          )}
          {props.vehicleProjects !== null && props.vehicleProjects.length > 0 && (
            <ul className="project-choices">
              {props.vehicleProjects.map((name) => (
                <li key={name}>
                  <div className="project-file">
                    <button type="button" className="project-choice"
                      onClick={() => props.onOpen({ source: 'vehicle_project', name, directory: folder?.root })}>
                      {name}
                    </button>
                    {folder && <IconButton icon="trash" en="Delete project" zh="删除工程" aria-description={name} onClick={() => {
                      const separator = folder.root.startsWith('/') ? '/' : '\\';
                      const path = folder.root + (folder.root.endsWith(separator) ? '' : separator) + name + projectSuffix;
                      setDeleting({ folder: folder.folder!, name, path });
                    }} />}
                  </div>
                  <ActionRefusal refusal={props.refusal} source={openChoiceSource({ source: 'vehicle_project', name })} />
                </li>
              ))}
            </ul>
          )}
          <form className="project-file-form" onSubmit={(event) => {
            event.preventDefault();
            props.onOpen(choice);
          }}>
            <label className="dialog-field">
              <span>File on server <span className="zh">服务端文件路径</span></span>
              <span className="text-field"><input value={file} onChange={(event) => setFile(event.target.value)} /></span>
            </label>
            <button className="chip" type="submit" disabled={!file}>Open file <span className="zh">打开文件</span></button>
            <ActionRefusal refusal={props.refusal} source={openChoiceSource(choice)} />
          </form>
        </section>
      </div>
      {deleting && <DeleteDialog en="Delete project?" zh="删除工程？" cancel={() => setDeleting(null)}
        confirm={() => props.onDelete(deleting.folder, deleting.name)}>
        <RunPath path={deleting.path} />
        <p className="dialog-note">This file cannot be recovered. Results and referenced files will stay in place.
          <span className="zh">工程文件删除后无法恢复。计算结果和引用的文件都会保留。</span>
        </p>
      </DeleteDialog>}
      {details && (
        <CenteredModalDialog className="choice-details" {...details.title} onDismiss={() => setDetails(null)}>
          <div className="dialog-body">
            <p className="dialog-note"><BilingualTitleText title={details.description} /></p>
            <code>{details.name}</code>
            <div className="form-buttons">
              <button className="chip" type="button" onClick={() => setDetails(null)}>Close <span className="zh">关闭</span></button>
            </div>
          </div>
        </CenteredModalDialog>
      )}
    </section>
  );
}
