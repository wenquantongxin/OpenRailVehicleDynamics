import { useState } from 'react';
import type { ProjectStartingPoint } from '../service/fetch_project_starting_points.ts';
import type { NamedFile } from '../service/vehicle_modeling_service_protocol.ts';
import { openChoiceSource, type OpenChoice, type SessionState } from '../session/vehicle_editing_session.ts';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { DockedPanelTitleStrip } from './DockedPanelTitleStrip.tsx';
import { startingPointsByCategory } from './group_project_starting_points_by_category.ts';

// What can be started or opened, as two different things side by side: the
// starting points a new project starts from, under their categories, and
// the projects and examples one can open for editing. Shown when nothing is
// open, and over the open session when New / Open is asked for; then it can
// be left back to the session without opening anything.

export function VehicleModelingStartPage(props: {
  startingPoints: ProjectStartingPoint[] | null;
  examples: NamedFile[];
  /** The projects of the folder, sorted by the service; null until listed. */
  vehicleProjects: string[] | null;
  vehicleProjectsDirectory: string | null;
  /** Why something cannot be offered. */
  problem: string | null;
  refusal: SessionState['commandRefusal'];
  /** The name of what the session edits, when the page is shown over it; null when nothing is open. */
  shownOver: string | null;
  onOpen: (choice: OpenChoice) => void;
  onLeave: () => void;
}) {
  const [file, setFile] = useState('');
  const choice: OpenChoice = { source: 'file', name: file };
  const back = props.shownOver === null ? undefined : (
    <button type="button" className="chip back-button" onClick={props.onLeave}>
      <span className="en">Back to {props.shownOver}</span>
      <span className="zh">返回</span>
    </button>
  );
  return (
    <div className={props.shownOver === null ? 'open-stage' : 'open-stage over-session'}>
      <section className="open-card" aria-label="New or open">
        <DockedPanelTitleStrip en="New / Open" zh="新建/打开" detail={back} />
        {props.problem !== null && <p className="open-problem">{props.problem}</p>}
        <div className="open-columns">
          <section className="open-column">
            <h2 className="open-column-title">
              New project <span className="zh">新建工程</span>
            </h2>
            {props.startingPoints !== null && props.startingPoints.length === 0 && (
              <p className="open-empty">
                No starting points available. <span className="zh">暂无可用的工程起点。</span>
              </p>
            )}
            {startingPointsByCategory(props.startingPoints ?? []).map(({ category, startingPoints }) => (
              <section className="open-category" key={`${category.en} ${category.zh}`}>
                <h3 className="open-category-title">
                  <BilingualTitleText title={category} />
                </h3>
                <div className="open-choices">
                  {startingPoints.map((startingPoint) => {
                    const choice: OpenChoice = { source: 'starting_point', startingPoint };
                    return (
                      <div key={startingPoint.name} className="template-choice">
                        <button type="button" className="open-choice" onClick={() => props.onOpen(choice)}>
                          <span className="choice-title"><BilingualTitleText title={startingPoint.title} /></span>
                          <span className="choice-description"><BilingualTitleText title={startingPoint.description} /></span>
                          <span className="choice-tag">{startingPoint.name}</span>
                        </button>
                        <ActionRefusal refusal={props.refusal} source={openChoiceSource(choice)} />
                      </div>
                    );
                  })}
                </div>
              </section>
            ))}
          </section>
          <section className="open-column vehicle-projects">
            <h2 className="open-column-title">
              Your projects <span className="zh">我的工程</span>
            </h2>
            <p className="open-column-note">
              Folder <span className="zh">文件夹</span> <span className="projects-folder">{props.vehicleProjectsDirectory ?? '—'}</span>
            </p>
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
            {props.vehicleProjects !== null && props.vehicleProjects.length === 0 && (
              <p className="open-empty">
                No saved projects. <span className="zh">暂无已保存的工程。</span>
              </p>
            )}
            {props.vehicleProjects !== null && props.vehicleProjects.length > 0 && (
              <ul className="project-choices">
                {props.vehicleProjects.map((name) => (
                  <li key={name}>
                    <button type="button" className="project-choice" onClick={() => props.onOpen({ source: 'vehicle_project', name })}>
                      {name}
                    </button>
                    <ActionRefusal refusal={props.refusal} source={openChoiceSource({ source: 'vehicle_project', name })} />
                  </li>
                ))}
              </ul>
            )}
            {props.examples.length > 0 && (
              <details className="edit-examples">
                <summary>Open an example for editing <span className="zh">打开示例本身来改</span></summary>
                <ul className="project-choices">
                  {props.examples.map(({ name, file }) => {
                    const choice: OpenChoice = { source: 'file', name: file };
                    return (
                      <li key={file}>
                        <button type="button" className="project-choice" onClick={() => props.onOpen(choice)}>{name}</button>
                        <ActionRefusal refusal={props.refusal} source={openChoiceSource(choice)} />
                      </li>
                    );
                  })}
                </ul>
              </details>
            )}
          </section>
        </div>
      </section>
    </div>
  );
}
