// The host owns the conversation with the provider. Only public messages,
// requests for page actions and their receipts cross this boundary.
export type Provider = 'anthropic' | 'openai';
export type ModelSettings = { model: string; effort: string };
export type ModelChoice = ModelSettings & { provider: Provider };
export const modelTitle = ({ model, effort }: ModelSettings) => `${model} · ${effort}`;

export const operations = ['click', 'fill', 'select', 'press', 'hover', 'read'] as const;
export type Action = { op: typeof operations[number]; target: number; value: string };
export type Call = { id: string; actions: Action[] };
export type Step = {
  action: Action;
  target: string;
  status: 'done' | 'failed' | 'unknown' | 'skipped';
  detail: string;
  ms: number;
};

export type Input = { page: string } & (
  | { kind: 'user'; text: string }
  | { kind: 'result'; call: string; steps: Step[]; stopped: boolean }
);
export type Answer = {
  kind: 'answer';
  text: string;
  call?: Call;
  usage?: { input: number; output: number; cached: number; written?: number };
  ms: number;
};
export type Entry = { time: string } & (Input | Answer | { kind: 'error'; text: string });
export type Request = { conversation?: string; provider: Provider; input: Input };
export type AssistantEvent =
  | { type: 'start'; conversation: string; exchange: string }
  | { type: 'delta'; text: string }
  | { type: 'warning'; text: string }
  | { type: 'record'; entry: Entry };

export function describeAction(action: Action) {
  return `${action.op} [${action.target}]${action.value ? ' ' + JSON.stringify(action.value) : ''}`;
}

export function recordText(entry: Entry): string {
  const lines = [`--- ${entry.time} · ${entry.kind} ---`];
  if (entry.kind === 'result') {
    lines.push(entry.call, ...entry.steps.map(s =>
      `${s.status} (${s.ms} ms) ${describeAction(s.action)} ${s.target}\n${s.detail}`));
    if (entry.stopped) lines.push('Interrupted · 操作中断');
  } else lines.push(entry.text);
  if (entry.kind === 'answer') {
    if (entry.call) lines.push('Requested · 模型请求，执行情况见回执', entry.call.id, ...entry.call.actions.map(describeAction));
    lines.push(`${entry.ms} ms`, JSON.stringify(entry.usage ?? {}));
  }
  if ('page' in entry) lines.push('Page · 页面', entry.page);
  return lines.join('\n') + '\n\n';
}

export const recordTitle = (settings: ModelSettings) => `ORVD · ${modelTitle(settings)}\n\n`;
