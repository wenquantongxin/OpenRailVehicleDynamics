import { viewPresets, type ViewPreset } from '../scene/vehicle_model_view_camera_presets.ts';
import { rowPathOfSubject, rowWithKey } from '../service/find_model_tree_rows.ts';
import { elementKey, sameSubject, subjectElement, type ModelTreeNode, type PropertyReading, type PropertySubject, type Vector3 } from '../service/vehicle_modeling_service_protocol.ts';
import { checkStatus, previewIsStale, type ReviewedAction, type SessionState, type VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import type { ResultCurvesSession } from '../session/result_curves_session.ts';
import { readJointMotion } from './joint_period.ts';
import type { SetModelView } from '../ui/VehicleModelView.tsx';

function describe(row: ModelTreeNode) {
  const element = subjectElement(row.subject);
  return { id: row.key, name: element?.name ?? row.title?.zh ?? row.key, kind: element?.kind };
}

function fields(properties: PropertyReading[]) {
  // Leave full tables, candidate lists and file paths in the editor.
  return properties.flatMap(p => {
    const numeric = p.valueKind === 'number' || p.valueKind === 'vector3';
    const seconds = p.valueKind === 'text' && p.name.endsWith('_seconds') && Number.isFinite(Number(p.value));
    if (!numeric && !seconds && p.valueKind !== 'rotation' && p.valueKind !== 'element_reference' && p.valueKind !== 'token') return [];
    return [{ name: p.name, title: p.title.zh, value: p.value, editable: numeric && p.editable }];
  });
}

export function workspaceContext(state: SessionState) {
  const row = state.selection && rowPathOfSubject(state.modelTree ?? [], state.selection)?.at(-1);
  return {
    project: state.vehicleProjectFile?.name ?? state.outline?.vehicleName,
    revision: state.revision, unsaved: state.hasUnsavedChanges, check: checkStatus(state),
    stalePreview: previewIsStale(state),
    selection: row ? { ...describe(row), properties: fields(state.properties) } : null,
  };
}

function findObjects(state: SessionState, query: string) {
  const terms = query.toLowerCase().trim().split(/\s+/);
  const matches: ReturnType<typeof describe>[] = [];
  function visit(row: ModelTreeNode) {
    if (row.provided && row.subject) {
      const item = describe(row);
      const title = state.elementKinds.find(kind => kind.kind === item.kind)?.title ?? row.title;
      const text = [item.id, item.name, title?.en, title?.zh].join(' ').toLowerCase();
      if (terms.every(t => text.includes(t))) matches.push(item);
    }
    row.children.forEach(visit);
  }
  state.modelTree?.forEach(visit);
  return { total: matches.length, objects: matches.slice(0, 30) };
}

export type ProposedEdit = {
  id: string;
  subject: PropertySubject;
  label: string;
} & ({
  tool: 'edit_property';
  property: string;
  before: number | Vector3 | null;
  value: number | Vector3;
} | {
  tool: ReviewedAction;
  args: Record<string, unknown>;
  description: string;
  before: string;
  value: string;
});

export const staleMessage = '工程或选区已变化，建议已失效。请重新发送要求。';

// One request and its tool continuations share this snapshot. A tool may move the
// selection itself, but a manual edit or project switch invalidates the request.
export class WorkspaceTurn {
  readonly initialContext: ReturnType<typeof workspaceContext>;
  private readonly session: VehicleEditingSession;
  private expected: SessionState;
  private proposed = false;
  private applied = false;
  private simulationProposed = false;
  private readonly results?: ResultCurvesSession;
  private pending?: ProposedEdit;

  constructor(session: VehicleEditingSession, results?: ResultCurvesSession) {
    this.session = session;
    this.results = results;
    this.expected = session.state;
    // Only the live edit guard advances when a tool selects or edits an object.
    this.initialContext = structuredClone(workspaceContext(this.expected));
  }

  isCurrent = (state: SessionState) => state.vehicle === this.expected.vehicle && state.revision === this.expected.revision &&
    (state.selection === this.expected.selection || sameSubject(state.selection, this.expected.selection)) &&
    !state.opening && !state.choosingWhatToOpen && !state.failure && !state.pendingRemoval && !state.creation && !state.attachmentChange;

  async run(tool: string, input: unknown, view: SetModelView | null) {
    const session = this.session;
    await session.afterPendingActions();
    const state = session.state;
    if (!this.isCurrent(state)) throw new Error(staleMessage);
    if (!input || typeof input !== 'object') throw new Error('工具参数无效。');
    const args = input as Record<string, unknown>;
    if (tool === 'find_objects' && typeof args.query === 'string') return findObjects(state, args.query);
    if (tool === 'set_view') {
      const { preset, frames, centerOfMass } = args;
      if ((preset !== 'keep' && !viewPresets.includes(preset as ViewPreset)) ||
          (frames !== null && typeof frames !== 'boolean') || (centerOfMass !== null && typeof centerOfMass !== 'boolean')) {
        throw new Error('视图设置无效。');
      }
      if (!view?.(preset as ViewPreset | 'keep', frames, centerOfMass)) throw new Error('当前没有可用的三维预览。');
      return { displayed: true, preset, frames, centerOfMass };
    }
    const row = typeof args.id === 'string' && rowWithKey(state.modelTree ?? [], args.id);
    if (!row || !row.provided) throw new Error('找不到该对象，请重新查询。');
    const subject = row.subject;
    // Groups can be browsed using IDs returned by their parent, but have no property subject.
    if (!subject) {
      if (tool !== 'inspect_object') throw new Error('分组只能查询，请选择具体对象。');
      return { ...describe(row), group: true, children: row.children.slice(0, 24).map(describe) };
    }
    if (tool === 'inspect_object') {
      const data = sameSubject(state.selection, subject) ? state : await session.inspect(subject);
      if (!this.isCurrent(session.state)) throw new Error(staleMessage);
      if (!data) throw new Error('无法读取该对象。');
      const a = data.attachment;
      return { ...describe(row), properties: fields(data.properties), children: row.children.slice(0, 24).map(describe),
        attachment: a && { summary: a.summary.zh, joint: a.joint, heldAt: a.heldAt } };
    }
    if (tool !== 'show_object' && (this.simulationProposed || (this.proposed && tool !== 'simulate_joint'))) {
      throw new Error('每轮只能确认一次建模修改和一次仿真。');
    }
    if (tool === 'attach_world_hinge' || tool === 'simulate_joint') {
      const target = subjectElement(subject);
      if (!target || state.modelOnly) throw new Error('请在工程中选取要操作的对象。');
      if (tool === 'simulate_joint' && (!this.results || state.job?.status === 'running')) throw new Error('当前无法启动仿真。');
      const params = tool === 'attach_world_hinge' ? { target, pivot_m: args.pivot_m, axis: args.axis }
        : { target, duration_s: args.duration_s, interval_s: args.interval_s };
      const plan = await session.reviewedAction(tool, params, true, this.isCurrent);
      if (!plan || !this.isCurrent(session.state)) throw new Error(session.state.failure ?? staleMessage);
      if ('error' in plan) throw new Error(plan.error);
      if (tool === 'simulate_joint') this.simulationProposed = true;
      else this.proposed = true;
      this.pending = { tool, id: row.key, subject, args: params, description: plan.description,
        label: tool === 'attach_world_hinge' ? '建立世界转动铰' : '运行仿真并分析关节角', before: plan.before, value: plan.after };
      return { proposal: this.pending };
    }
    if (tool !== 'show_object' && tool !== 'edit_property') throw new Error('未知操作。');
    if (!sameSubject(state.selection, subject)) {
      await session.select(subject, 'browse', this.isCurrent);
      if (session.state.vehicle !== state.vehicle || session.state.revision !== state.revision ||
          !sameSubject(session.state.selection, subject)) throw new Error(staleMessage);
      this.expected = session.state;
    }
    if (tool === 'show_object') return { selected: describe(row) };
    const field = session.state.properties.find(p => p.name === args.property);
    const value = args.value;
    if (!field?.editable || !((field.valueKind === 'number' && Number.isFinite(value)) ||
        (field.valueKind === 'vector3' && Array.isArray(value) && value.length === 3 && value.every(Number.isFinite)))) {
      throw new Error('只允许修改可编辑的数值或三分量向量，请核对字段和单位。');
    }
    this.proposed = true;
    const proposal: ProposedEdit = { tool, id: row.key, subject, property: field.name, label: field.title.zh,
      before: field.value, value: value as number | Vector3 };
    return { proposal };
  }

  async apply(edit: ProposedEdit) {
    const session = this.session;
    if (edit.tool !== 'edit_property') {
      if (this.pending !== edit || !this.isCurrent(session.state)) throw new Error(staleMessage);
      this.pending = undefined;
      if (edit.tool === 'simulate_joint' && session.state.job?.status === 'running') throw new Error('已有任务在运行。');
      const result = await session.reviewedAction(edit.tool, edit.args, false, this.isCurrent);
      if (!result || session.state.failure) throw new Error(session.state.failure ?? staleMessage);
      this.expected = session.state;
      if ('error' in result) throw new Error(result.error);
      const receipt = { applied: true, id: edit.id, property: edit.label, ...result, jointId: elementKey(result.joint),
        revision: session.state.revision, check: checkStatus(session.state), stalePreview: previewIsStale(session.state),
        issues: session.state.check?.report.refusals.slice(0, 3).map(item => item.messageZh ?? item.message) };
      if (edit.tool === 'attach_world_hinge') return receipt;
      const { samples, raw, interval } = result;
      if (!samples || !raw || !interval || !this.results || receipt.check !== 'passed') throw new Error('工程未就绪，未启动仿真。');
      const previous = session.state.job?.job_id;
      await session.requestJobAction({ command: 'start_job' }, this.isCurrent);
      let job = session.state.job;
      if (!job || job.job_id === previous) throw new Error(session.state.commandRefusal?.message ?? '未启动仿真。');
      const jobId = job.job_id;
      while (job.status === 'running') {
        await new Promise(resolve => setTimeout(resolve, 200));
        await session.refreshRunningJob();
        job = session.state.job;
        if (!job || job.job_id !== jobId || !this.isCurrent(session.state)) throw new Error(session.state.failure ?? staleMessage);
      }
      if (job.status !== 'completed' || !job.result_directory) throw new Error('仿真未完成，状态为 ' + job.status);
      if (job.reason) throw new Error('仿真提前结束，请查看任务详情。未计算周期。');
      const simulation = await readJointMotion(this.results, job.result_directory, result.joint.name, samples, raw, interval);
      if (!this.isCurrent(session.state)) throw new Error(staleMessage);
      return { ...receipt, jobId, simulation };
    }
    const guard = (state: SessionState) => this.isCurrent(state) && sameSubject(state.selection, edit.subject) &&
      state.properties.some(p => p.name === edit.property && p.editable && JSON.stringify(p.value) === JSON.stringify(edit.before));
    if (this.applied || !guard(session.state)) throw new Error(staleMessage);
    this.applied = true;
    const ok = await session.setProperty(edit.subject, edit.property, edit.value, guard);
    const state = session.state;
    if (!ok) {
      if (!guard(state)) throw new Error(state.failure ?? staleMessage);
      throw new Error(state.editRefusal?.message ?? '未能应用修改。');
    }
    this.expected = state;
    const after = state.properties.find(p => p.name === edit.property)?.value;
    return { applied: true, id: edit.id, property: edit.property, before: edit.before, after,
      revision: state.revision, check: checkStatus(state), stalePreview: previewIsStale(state),
      issues: state.check?.report.refusals.slice(0, 3).map(item => item.messageZh ?? item.message) };
  }
}
