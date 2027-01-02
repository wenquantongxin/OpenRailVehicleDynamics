import { randomUUID } from 'node:crypto';
import { appendFile, mkdir, readFile, realpath } from 'node:fs/promises';
import type { ServerResponse } from 'node:http';
import { join, sep } from 'node:path';
import { recordText, recordTitle, type AssistantEvent, type Entry, type Input, type ModelChoice, type Provider, type Request, type Step } from '../src/assistant/assistant_protocol.ts';
import { apiFailure, AssistantError, modelConversation, type Conversation, type ModelConfiguration } from './assistant_models.ts';

export interface AssistantOptions {
  assistantConfig?: string;
  assistantRecords?: string;
  staticDirectory: string;
  vehicleProjectsDirectory: string;
}

async function readModels(path: string) {
  const configured = new Map<Provider, ModelConfiguration>();
  const raw = await readFile(path, 'utf8');
  try {
    const config = JSON.parse(raw);
    for (const provider of ['anthropic', 'openai'] as const) {
      const entry = config[provider];
      if (entry === undefined || entry.api_key === '') continue;
      const { model, effort, api_key } = entry;
      if (![model, effort, api_key].every(value => typeof value === 'string' && value.trim())) throw new Error();
      configured.set(provider, { model, effort, apiKey: api_key.trim() });
    }
  } catch {
    // JSON.parse errors can quote the line containing the secret.
    throw new Error('Invalid --assistant-config. Check JSON, model, effort and api_key.');
  }
  return configured;
}

interface Chat {
  id: string;
  provider: Provider;
  config: ModelConfiguration;
  model: Conversation;
  directory: string;
  started: boolean;
  exchange?: string;
  pending?: string;
  active?: AbortController;
}

async function writeEntry(chat: Chat, entry: Entry) {
  const file = join(chat.directory, 'conversation.txt');
  if (!chat.started) {
    await mkdir(chat.directory, { recursive: true });
    await appendFile(file, recordTitle(chat.config), { mode: 0o600 });
    chat.started = true;
  }
  await appendFile(file, recordText(entry));
}

function validInput(item: Input) {
  const steps = (list: Step[]) => Array.isArray(list) && list.every(s =>
    s?.action && typeof s.action.value === 'string' && typeof s.detail === 'string');
  if (!item || typeof item.page !== 'string') return false;
  if (item.kind === 'user') return typeof item.text === 'string' &&
    (item.waitingFor === undefined || typeof item.waitingFor === 'string') &&
    (item.progress === undefined || (!!item.waitingFor && steps(item.progress)));
  return (item.kind === 'result' || item.kind === 'job') && typeof item.call === 'string' &&
    typeof item.stopped === 'boolean' && steps(item.steps);
}

export async function createAssistantService(options: AssistantOptions, transport: typeof fetch = fetch) {
  const { assistantConfig, assistantRecords } = options;
  if (!!assistantConfig !== !!assistantRecords) throw new Error('Use --assistant-config FILE and --assistant-records DIRECTORY together.');
  if (assistantConfig && assistantRecords) {
    const config = await realpath(assistantConfig);
    const records = await realpath(assistantRecords).catch(() => assistantRecords);
    for (const folder of [options.staticDirectory, options.vehicleProjectsDirectory]) {
      const root = await realpath(folder).catch(() => folder);
      if ([config, records].some(p => p === root || p.startsWith(root + sep))) {
        throw new Error('Keep assistant files outside the web and project directories.');
      }
    }
  }
  const configured = assistantConfig ? await readModels(assistantConfig) : new Map<Provider, ModelConfiguration>();

  // Like the project itself this service has one operator. Starting a new
  // conversation releases the previous native history, never its disk record.
  let chat: Chat | undefined;
  async function respond(request: Request | { interrupt: string }, response: ServerResponse) {
    if ('interrupt' in request) {
      if (!chat || !request.interrupt || chat.exchange !== request.interrupt) return response.writeHead(409).end();
      chat.active?.abort();
      // The response may already have left the server. Only the browser
      // knows that none of the requested actions have been dispatched.
      if (chat.pending) {
        const text = 'Interrupted · 已停止，本次回复的动作均未执行';
        chat.model.add('The user interrupted this reply before any action was dispatched.', chat.pending);
        chat.pending = undefined;
        await writeEntry(chat, { kind: 'error', text, time: new Date().toISOString() });
      }
      response.writeHead(204).end();
      return;
    }
    const send = (event: AssistantEvent) => {
      if (!response.destroyed) response.write(JSON.stringify(event) + '\n');
    };
    const problem = (text: string) => send({ type: 'record', entry: { time: new Date().toISOString(), kind: 'error', text } });
    response.writeHead(200, { 'Content-Type': 'application/x-ndjson; charset=utf-8', 'Cache-Control': 'no-store' });
    try {
      const { provider, conversation, input } = request;
      const config = configured.get(provider);
      if (!config || !validInput(input)) return problem('Invalid request · 请检查助手配置和请求');
      if (chat?.active) return problem('Busy · 上一次请求还未结束');
      if (!conversation && input.kind === 'user') {
        const id = new Date().toISOString().replaceAll(':', '-') + '-' + randomUUID();
        chat = { id, provider, config, directory: join(assistantRecords!, id), started: false,
          model: modelConversation(provider, config, transport) };
      } else if (!chat || conversation !== chat.id || provider !== chat.provider) {
        return problem('Session ended · 请新建对话');
      }
      // A normal new turn can recover from a lost reply. During a job, only
      // the first question carries the receipt, and it must match the call.
      if (input.kind !== 'user' || input.waitingFor) {
        const receipt = input.kind === 'user' ? (input.progress && input.waitingFor) :
          input.kind === 'result' ? input.call : undefined;
        if (receipt !== chat.pending) return problem('Stale action · 操作已过期');
      }
      await exchange(chat, input, response, send);
    } catch {
      problem('Assistant unavailable · 助手请求失败');
    } finally {
      response.end();
    }
  }
  const providers: ModelChoice[] = Array.from(configured, ([provider, { model, effort }]) => ({ provider, model, effort }));
  return { providers, respond, stop: () => chat?.active?.abort() };
}

async function exchange(chat: Chat, input: Input, response: ServerResponse, send: (event: AssistantEvent) => void) {
  const controller = new AbortController();
  chat.active = controller;
  const start = Date.now();
  response.on('close', () => controller.abort());
  chat.exchange = randomUUID();
  send({ type: 'start', conversation: chat.id, exchange: chat.exchange });

  async function record(entry: Entry) {
    try {
      await writeEntry(chat, entry);
    } catch {
      send({ type: 'warning', text: 'Record incomplete · 自动记录写入失败，请导出对话' });
    }
    send({ type: 'record', entry });
  }
  try {
    if (chat.pending && input.kind === 'user' && !input.progress) {
      chat.model.add('Receipt lost. Outcome unknown. Read the current page before continuing. Do not repeat the action.', chat.pending);
    }
    chat.pending = undefined;
    await record({ ...input, time: new Date().toISOString() });
    if (input.kind === 'user' && input.progress) {
      const { progress, ...question } = input;
      chat.model.add(JSON.stringify({ kind: 'result', call: input.waitingFor, steps: progress }),
        input.waitingFor, JSON.stringify(question));
    } else {
      chat.model.add(JSON.stringify(input), input.kind === 'result' ? input.call : undefined);
    }
    if (input.kind !== 'user' && input.stopped) return;
    controller.signal.throwIfAborted();
    const answer = await chat.model.respond(controller.signal, text => send({ type: 'delta', text }));
    if (!answer.text && !answer.call) throw new AssistantError('Empty reply · 模型没有返回文字或操作');
    chat.pending = answer.call?.id;
    await record({ kind: 'answer', ...answer, ms: Date.now() - start, time: new Date().toISOString() });
  } catch (error) {
    const text = controller.signal.aborted ? 'Interrupted · 请求中断' : apiFailure(error, chat.config.apiKey);
    await record({ kind: 'error', text, time: new Date().toISOString() });
  } finally {
    chat.active = undefined;
  }
}
