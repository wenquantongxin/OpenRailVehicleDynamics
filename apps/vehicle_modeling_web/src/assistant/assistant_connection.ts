import type { Answer, AssistantEvent, Request } from './assistant_protocol.ts';

// A browser abort can race the last bytes of an answer. Tell the host which
// reply was discarded, even if it has already finished sending it.
export async function interrupt(exchange: string) {
  const response = await fetch('/api/assistant', {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ interrupt: exchange }),
    signal: AbortSignal.timeout(3000),
  });
  if (!response.ok) throw new Error();
}

// A completed answer (not a delta) may request an action. Never replay a
// POST after a network failure: an earlier click may have taken effect.
export async function askAssistant(request: Request, signal: AbortSignal, receive: (event: AssistantEvent) => void) {
  const response = await fetch('/api/assistant', {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(request), signal,
  });
  if (!response.ok || !response.body) throw new Error('Assistant unavailable · 助手服务未响应');
  const reader = response.body.pipeThrough(new TextDecoderStream()).getReader();
  let pending = '';
  let answer: Answer | undefined;
  let finished = false;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    pending += value;
    const lines = pending.split('\n');
    pending = lines.pop()!;
    for (const line of lines) {
      signal.throwIfAborted();
      const event: AssistantEvent = JSON.parse(line);
      receive(event);
      if (event.type === 'record') {
        const entry = event.entry;
        if (entry.kind === 'answer') answer = entry;
        finished = entry.kind === 'answer' || entry.kind === 'error' ||
          ((entry.kind === 'result' || entry.kind === 'job') && entry.stopped);
      }
    }
  }
  if (pending || !finished) throw new Error('Incomplete reply · 连接中断，请先核对页面');
  return answer?.call;
}
