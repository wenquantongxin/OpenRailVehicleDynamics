import assert from 'node:assert/strict';
import { createServer, type IncomingMessage, type ServerResponse } from 'node:http';
import type { AddressInfo } from 'node:net';
import { test, type TestContext } from 'node:test';

import { handleModelingChat } from '../server/modeling_agent.ts';

const question = {
  context: { revision: 9, selection: { id: 'chosen' } },
  messages: [{ id: 'a', role: 'user', parts: [{ type: 'text', text: '现在选中了什么？' }] }],
};

// Local protocol fixtures only. No credentials or model configuration from the developer’s shell.
async function fixture(t: TestContext, env: NodeJS.ProcessEnv, reply?: (req: IncomingMessage, res: ServerResponse) => void,
  path = '/api/chat') {
  const http = createServer((req, res) => {
    if (req.url === path) void handleModelingChat(req, res, '127.0.0.1', env);
    else if (reply) reply(req, res);
    else assert.fail('Unexpected model request');
  });
  await new Promise<void>(resolve => http.listen(0, '127.0.0.1', resolve));
  t.after(() => http.close());
  const origin = 'http://127.0.0.1:' + (http.address() as AddressInfo).port;
  env.ORVD_AI_BASE_URL = origin + '/v1';
  const url = origin + path;
  return {
    status: async () => (await fetch(url)).json(),
    post: (body: object = question, pageOrigin = origin) => fetch(url, {
      method: 'POST', headers: { origin: pageOrigin, 'content-type': 'application/json' }, body: JSON.stringify(body),
    }),
  };
}

test('chat is optional, local to the page and rejects unsuitable requests before contacting a model', async t => {
  const env = { ORVD_AI_PROVIDER: 'openai', ORVD_AI_MODEL: 'model', OPENAI_API_KEY: '' };
  const { status, post } = await fixture(t, env);
  assert.deepEqual(await status(), { configured: false, provider: 'openai', model: 'model' });
  assert.equal((await post()).status, 503);
  env.OPENAI_API_KEY = 'local-fixture';
  assert.deepEqual(await status(), { configured: true, provider: 'openai', model: 'model' });
  assert.equal((await post(question, 'https://example.org')).status, 403);
  assert.equal((await post({ ...question, messages: [] })).status, 400);
  assert.equal((await post({ ...question, context: { revision: 9, selection: { id: 'x'.repeat(300000) } } })).status, 413);
});

test('Responses streams a typed client tool call, with the selection in the model input', async t => {
  let request = '';
  const env = { ORVD_AI_PROVIDER: 'openai', ORVD_AI_MODEL: 'model', OPENAI_API_KEY: 'local-fixture' };
  const { post } = await fixture(t, env, (req, res) => {
    assert.equal(req.url, '/v1/responses');
    req.setEncoding('utf8').on('data', part => { request += part; }).on('end', () => {
      const item = { type: 'function_call', id: 'fc_1', call_id: 'call_1', name: 'inspect_object', arguments: '' };
      const args = JSON.stringify({ id: 'chosen' });
      res.writeHead(200, { 'content-type': 'text/event-stream' });
      for (const chunk of [
        { type: 'response.created', response: { id: 'resp_1', created_at: 1, model: 'model' } },
        { type: 'response.output_item.added', output_index: 0, item },
        { type: 'response.function_call_arguments.delta', output_index: 0, item_id: item.id, delta: args },
        { type: 'response.output_item.done', output_index: 0, item: { ...item, arguments: args, status: 'completed' } },
        { type: 'response.completed', response: {} },
      ]) res.write('data: ' + JSON.stringify(chunk) + '\n\n');
      res.end();
    });
  });
  const response = await post();
  assert.equal(response.headers.get('x-vercel-ai-ui-message-stream'), 'v1');
  const stream = await response.text();
  assert.match(stream, /"type":"tool-input-available".*"toolName":"inspect_object".*"input":\{"id":"chosen"\}/);
  assert.doesNotMatch(stream, /local-fixture|tool-output/);
  const { tools, input, store } = JSON.parse(request);
  assert.match(JSON.stringify(input), /chosen/);
  assert.equal(store, false);
  assert.deepEqual(tools.map((tool: { name: string }) => tool.name).sort(),
    ['attach_world_hinge', 'edit_property', 'find_objects', 'inspect_object', 'set_view', 'show_object', 'simulate_joint']);
});

test('Claude Opus 5.6 receives high effort and the tool output on continuation and streams the answer', async t => {
  const env = { ORVD_AI_PROVIDER: 'anthropic', ORVD_AI_MODEL: 'claude-opus-5-6', ORVD_AI_EFFORT: 'high', ANTHROPIC_API_KEY: 'local-fixture' };
  let request = '';
  const { post, status } = await fixture(t, env, (req, res) => {
    assert.equal(req.url, '/v1/messages');
    assert.equal(req.headers['anthropic-version'], '2026-10-21');
    assert.equal(req.headers['x-api-key'], 'local-fixture');
    req.setEncoding('utf8').on('data', part => { request += part; }).on('end', () => {
      res.writeHead(200, { 'content-type': 'text/event-stream' });
      for (const chunk of [
        { type: 'message_start', message: { id: 'msg_1', model: 'model', role: 'assistant', usage: { input_tokens: 1 } } },
        { type: 'content_block_start', index: 0, content_block: { type: 'text', text: '' } },
        { type: 'content_block_delta', index: 0, delta: { type: 'text_delta', text: '选中了构架' } },
        { type: 'content_block_stop', index: 0 },
        { type: 'message_delta', delta: { stop_reason: 'end_turn' }, usage: { output_tokens: 1 } },
        { type: 'message_stop' },
      ]) res.write('event: ' + chunk.type + '\ndata: ' + JSON.stringify(chunk) + '\n\n');
      res.end();
    });
  });
  const tool = { type: 'tool-inspect_object', toolCallId: 'call_1', state: 'output-available',
    input: { id: 'chosen' }, output: { name: 'car_2/front_bogie_frame' } };
  const metadata = { type: 'custom', kind: 'anthropic.message_start', providerMetadata: { anthropic: { id: 'msg_1' } } };
  assert.deepEqual(await status(), { configured: true, provider: 'anthropic', model: 'claude-opus-5-6', effort: 'high' });
  const response = await post({ ...question, messages: [...question.messages, { id: 'b', role: 'assistant', parts: [metadata, tool] }] });
  assert.match(await response.text(), /选中了构架/);
  const body = JSON.parse(request);
  assert.equal(body.model, 'claude-opus-5-6');
  assert.equal(body.output_config.effort, 'high');
  assert.notEqual(body.thinking?.type, 'disabled');
  assert.match(request, /tool_result.*car_2\/front_bogie_frame/);
  env.ORVD_AI_EFFORT = 'invalid';
  assert.equal((await post()).status, 400);
});

test('the page assistant offers only serial UI tools and rejects modelling tool history', async t => {
  const env = { ORVD_AI_PROVIDER: 'anthropic', ORVD_AI_MODEL: 'model', ANTHROPIC_API_KEY: 'local-fixture' };
  let request = '';
  const { post } = await fixture(t, env, (req, res) => {
    req.setEncoding('utf8').on('data', part => { request += part; }).on('end', () => {
      res.writeHead(401, { 'content-type': 'application/json' });
      res.end('{}');
    });
  }, '/api/chat?agent=ui');
  const context = { page: '[1] Overview 全景' };
  const foreign = { type: 'tool-inspect_object', toolCallId: 'a', state: 'output-available', input: { id: 'chosen' }, output: {} };
  const messages = [...question.messages, { id: 'b', role: 'assistant', parts: [foreign] }];
  assert.equal((await post({ context, messages })).status, 400);
  assert.equal(request, '');
  await (await post({ ...question, context })).text();
  const body = JSON.parse(request);
  assert.deepEqual(body.tools.map((tool: { name: string }) => tool.name).sort(), ['observe', 'operate']);
  assert.equal(body.tool_choice.disable_parallel_tool_use, true);
  assert.match(JSON.stringify(body.messages), /Overview/);
});

test('Claude page chat budgets 256K across history and generation and propagates truncation', async t => {
  const env = { ORVD_AI_PROVIDER: 'anthropic', ORVD_AI_MODEL: 'claude-opus-5-6', ORVD_AI_EFFORT: 'high', ANTHROPIC_API_KEY: 'local-fixture' };
  const requests: number[] = [];
  let inputTokens = 200_000;
  const { post } = await fixture(t, env, (req, res) => {
    let data = '';
    req.setEncoding('utf8').on('data', part => { data += part; }).on('end', () => {
      const body = JSON.parse(data);
      if (req.url === '/v1/messages/count_tokens') {
        assert.ok(body.tools && body.system && body.messages);
        assert.equal(body.max_tokens, undefined);
        res.writeHead(200, { 'content-type': 'application/json' });
        res.end(JSON.stringify({ input_tokens: inputTokens }));
        return;
      }
      assert.equal(req.url, '/v1/messages');
      requests.push(body.max_tokens);
      res.writeHead(200, { 'content-type': 'text/event-stream' });
      for (const chunk of [
        { type: 'message_start', message: { id: 'm', model: env.ORVD_AI_MODEL, role: 'assistant', usage: { input_tokens: inputTokens } } },
        { type: 'message_delta', delta: { stop_reason: 'max_tokens' }, usage: { output_tokens: body.max_tokens } },
        { type: 'message_stop' },
      ]) res.write('event: ' + chunk.type + '\ndata: ' + JSON.stringify(chunk) + '\n\n');
      res.end();
    });
  }, '/api/chat?agent=ui');
  const long = { context: { page: 'Overview' }, messages: Array.from({ length: 101 }, (_, i) => ({
    id: String(i), role: i % 2 ? 'assistant' : 'user', parts: [{ type: 'text', text: 'x'.repeat(3000) }],
  })) };
  assert.match(await (await post()).text(), /"finishReason":"length"/);
  assert.match(await (await post(long)).text(), /"finishReason":"length"/);
  inputTokens = 256_000;
  assert.match(await (await post(long)).text(), /超出可用上下文/);
  assert.deepEqual(requests, [128_000, 56_000]);
});

test('Claude requests keep raw provider errors out of chat', async t => {
  const env = { ORVD_AI_PROVIDER: 'anthropic', ORVD_AI_MODEL: 'model', ANTHROPIC_API_KEY: 'local-fixture' };
  const { post } = await fixture(t, env, (req, res) => {
    assert.equal(req.url, '/v1/messages');
    res.writeHead(401, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ type: 'error', error: { type: 'authentication_error', message: 'local-fixture' } }));
  });
  const stream = await (await post()).text();
  assert.match(stream, /密钥/);
  assert.doesNotMatch(stream, /local-fixture/);
});
