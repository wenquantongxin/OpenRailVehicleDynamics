import type { ElementReference, Vector3 } from '../src/service/vehicle_modeling_service_protocol.ts';

type Command = { command: string; [key: string]: unknown };
type Request = {
  id: number; command: string; revision: number; target: ElementReference; review: boolean;
  pivot_m?: Vector3; axis?: string; duration_s?: number; interval_s?: number;
};

// The same native properties and commands as the editor. Recompute the plan at
// approval, under the service queue, so no command from another tab can interleave.
export async function hingeCommand(request: Request, exchange: (line: string) => Promise<string>) {
  const { id, target, revision, review } = request;
  const send = async (command: Command) => JSON.parse(await exchange(JSON.stringify({ id, ...command })));
  const refuse = (message: string) => JSON.stringify({ id, ok: false, error: { subject: null, property: null, message, message_zh: message } });
  const steps: Command[] = [];
  if (typeof review !== 'boolean') return refuse('请明确预览或执行。');
  const outline = await send({ command: 'get_outline' });
  if (!outline.ok || outline.revision !== revision) return refuse('工程已变化，请重新发送要求。');
  const elements: ElementReference[] = outline.result.elements;
  if (!target || !elements.some(e => e.kind === target.kind && e.name === target.name) ||
      elements.filter(e => e.kind === 'rigid_body').length !== 1 || target.name.includes('/')) {
    return refuse('此操作需要一个独立的单刚体工程。');
  }
  const read = async (subject: object) => {
    const answer = await send({ command: 'get_properties', subject });
    if (!answer.ok) throw Error(answer.error.message);
    return Object.fromEntries(answer.result.properties.map((p: {name: string; value: unknown}) => [p.name, p.value]));
  };
  let details;
  if (request.command === 'attach_world_hinge') {
    const { pivot_m: pivot, axis } = request;
    if (target.kind !== 'rigid_body' || !Array.isArray(pivot) || pivot.length !== 3 || !pivot.every(Number.isFinite) ||
        !axis || !['X', 'Y', 'Z'].includes(axis)) return refuse('请检查刚体、铰点与转轴。');
    const body = await read({ element: target });
    const position = body['initial_state.position_meters'];
    const rotation = body['initial_state.rotation_reference_from_body']?.roll_pitch_yaw_radians;
    const zero = (v: unknown) => Array.isArray(v) && v.length === 3 && v.every(x => x === 0);
    if (!position || !zero(rotation) || (await read({ settings: 'initial_conditions' })).reference_frame !== 'world' ||
        !zero(body['initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second']) ||
        !zero(body['initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second'])) {
      return refuse('请选择初始静止且与世界坐标系对齐的自由刚体。');
    }
    const anchor = pivot.map((x, i) => position[i] + x);
    const joint = { kind: 'revolute_joint', name: target.name + '_hinge' };
    const parent = joint.name + '_world', child = joint.name + '_local';
    if (elements.some(e => [parent, child, joint.name].includes(e.name))) return refuse('铰或标记点名称已存在。');
    const marker = (name: string, owner: string, point: number[]) => ({
      command: 'add_element', kind: 'fixed_frame', name, properties: { body_name: owner, position_in_body_frame_meters: point },
    });
    steps.push(marker(parent, 'world', anchor), marker(child, target.name, pivot), {
      command: 'set_attachment', body: target, attachment: { joint: { ...joint, properties: {
        parent_frame_name: parent, child_frame_name: child, axis_in_parent_frame: ['X', 'Y', 'Z'].map(a => Number(axis === a)),
        damping_newton_metre_seconds_per_radian: 0, 'initial_state.position_radians': 0, 'initial_state.angular_rate_radians_per_second': 0,
      } } },
    });
    details = { joint, pivot, anchor, axis, before: '自由刚体', after: '绕世界 ' + axis + ' 轴转动',
      description: '本体铰点 [' + pivot.join(', ') + '] m，世界铰点 [' + anchor.join(', ') + '] m。新增两个标记点及无阻尼铰，保持初始姿态，静止释放。' };
  } else {
    const { duration_s: duration, interval_s: interval } = request;
    if (target.kind !== 'revolute_joint' || typeof duration !== 'number' || typeof interval !== 'number' ||
        !(duration > 0 && interval > 0 && interval <= duration)) return refuse('请指定转动铰、正时长和有效分析间隔。');
    const subject = { settings: 'simulation_settings' };
    const timing = await read(subject);
    const raw = Number(timing.sample_period_seconds);
    const ticks = (s: number) => Math.round(s * 1e9);
    if (!(raw > 0) || ![duration, interval].every(s => Number.isSafeInteger(ticks(s)) && ticks(s) / 1e9 === s && ticks(s) % ticks(raw) === 0)
        || ticks(duration) % ticks(interval) !== 0) return refuse('时长和分析间隔须对齐原始输出间隔 ' + raw + ' s，分析间隔须整除时长。');
    const samples = ticks(duration) / ticks(raw) + 1;
    if (samples > 100001) return refuse('请缩短时长，单次对话分析最多读取 100001 个原始样本。');
    for (const [property, value] of Object.entries({ duration_seconds: duration, frame_period_seconds: interval })) {
      if (Number(timing[property]) !== value) steps.push({ command: 'set_property', subject, property, value: value.toFixed(9) });
    }
    details = { joint: target, duration, interval, raw, samples, before: timing.duration_seconds + ' s', after: duration + ' s',
      description: '分析及回放间隔 ' + interval + ' s，原始输出保持 ' + raw + ' s。更新时长与回放间隔，检查后运行并读取关节角。' };
  }
  const receipt = { ...details, edits: steps.length };
  if (review) return JSON.stringify({ ...outline, result: receipt });
  let applied = 0;
  let last = outline;
  for (const step of steps) {
    last = await send(step);
    if (!last.ok) break;
    applied++;
  }
  if (last.ok) last = await send({ command: 'check' });
  if (last.ok && last.result.passed) return JSON.stringify({ ...last, result: receipt });
  const reason = last.ok ? last.result.refusals[0]?.message : last.error.message;
  while (applied-- > 0) {
    if (!(await send({ command: 'undo' })).ok) throw Error('Failed to restore draft');
  }
  // Undo advances the revision. Return the new envelope for a UI refresh.
  return JSON.stringify({ ...await send({ command: 'get_session' }), result: { error: reason ?? '工程检查失败' } });
}
