import { useChat } from '@ai-sdk/react';
import { DefaultChatTransport, isToolUIPart, lastAssistantMessageIsCompleteWithToolCalls } from 'ai';
import { useEffect, useRef, useState } from 'react';

import { PageControls } from '../agent/page_controls.ts';
import { FloatingChat } from './FloatingChat.tsx';

type Receipt = { page: string; done?: string[]; error?: string; jpeg?: string };
const limit = 30;

function Progress({ steps }: { steps: number }) {
  const [seconds, setSeconds] = useState(0);
  useEffect(() => {
    const start = Date.now();
    const timer = window.setInterval(() => setSeconds(Math.floor((Date.now() - start) / 1000)), 1000);
    return () => clearInterval(timer);
  }, []);
  return <span className="chat-progress" role="status">
    {seconds < 5 ? '正在操作' : '等待模型 ' + seconds + ' s'} · {steps}/{limit}
  </span>;
}

export default function PageChat() {
  const [model, setModel] = useState('');
  const [text, setText] = useState('');
  const [notice, setNotice] = useState('');
  const [paused, setPaused] = useState(false);
  const [collapsed, setCollapsed] = useState(false);
  const composer = useRef<HTMLTextAreaElement>(null);
  const resumeButton = useRef<HTMLButtonElement>(null);
  const list = useRef<HTMLDivElement>(null);
  const task = useRef<{ controls: PageControls; abort: AbortController; initial: string; steps: number } | null>(null);
  const lastFailure = useRef('');
  useEffect(() => {
    const signal = new AbortController();
    fetch('/api/chat?agent=ui', { signal: signal.signal }).then(r => r.json()).then(info => {
      if (info.configured && info.provider === 'anthropic') setModel([info.model, info.effort].filter(Boolean).join(' · '));
      else setNotice('请在本机服务端配置 Claude。');
    }).catch(() => { if (!signal.signal.aborted) setNotice('无法读取模型配置。'); });
    return () => { signal.abort(); task.current?.abort.abort(); };
  }, []);

  const { messages, sendMessage, addToolOutput, stop, status, error, clearError, setMessages } = useChat({
    transport: new DefaultChatTransport({
      api: '/api/chat?agent=ui',
      prepareSendMessagesRequest: ({ messages }) => {
        // Only the newest page is actionable. Keep the action history, not all past DOM snapshots.
        const last = messages.at(-1)?.parts.at(-1);
        return { body: { context: { page: task.current?.initial }, messages: messages.map(message => ({
          ...message, parts: message.parts.map(p => {
            if (!isToolUIPart(p) || p === last || p.state !== 'output-available') return p;
            const { done, error } = p.output as Receipt;
            return { ...p, output: { done, error, page: 'Previous view.' } };
          }),
        })) } };
      },
    }),
    sendAutomaticallyWhen: options => {
      const t = task.current;
      if (!t || !lastAssistantMessageIsCompleteWithToolCalls(options)) return false;
      if (t.steps < limit) return true;
      setNotice(`已达到本轮 ${limit} 步上限。点“继续”或输入新的要求。`);
      setPaused(true);
      return false;
    },
    onFinish: ({ finishReason, message, isAbort, isError, isDisconnect }) => {
      if (!task.current || isAbort || isError || isDisconnect) return;
      // The same assistant message contains previous steps. Inspect only the last one.
      const parts = message.parts;
      let i = parts.length;
      while (i && parts[i - 1]?.type !== 'step-start') i--;
      const step = parts.slice(i);
      if (finishReason === 'length' || !step.some(p => isToolUIPart(p) ? p.state === 'output-available'
        : p.type === 'text' && p.text.trim())) {
        task.current = null;
        setPaused(true);
        setNotice(finishReason === 'length'
          ? '模型达到本次输出上限，已暂停。请核对当前页面后点“继续”。'
          : '模型未返回文字或可用操作，已暂停。可点“继续”。');
      }
    },
    onToolCall: async ({ toolCall }) => {
      const t = task.current;
      if (!t || ++t.steps > limit) return;
      const { toolName: tool, toolCallId } = toolCall;
      const input = toolCall.input as { image?: boolean; actions?: Parameters<PageControls['operate']>[0] };
      let done: string[] = [], error;
      try {
        if (tool === 'operate' && input.actions) done = await t.controls.operate(input.actions, t.abort.signal);
        else if (tool === 'observe') done = [input.image ? '查看三维视口' : '查看页面'];
        else throw Error('未知操作。');
      } catch (e) {
        error = e instanceof Error ? e.message : '操作失败。';
      }
      if (t !== task.current) return;
      const view = t.controls.read(tool === 'observe' && input.image);
      const failed = error ? JSON.stringify([input, view.page]) : '';
      if (failed && failed === lastFailure.current) {
        task.current = null;
        setNotice('同一操作连续失败，已停止。');
      }
      lastFailure.current = failed;
      void addToolOutput({ tool, toolCallId, output: { done, error, ...view } });
    },
  });
  const busy = status === 'submitted' || status === 'streaming';
  useEffect(() => {
    if (paused && !busy) (collapsed ? resumeButton : composer).current?.focus({ preventScroll: true });
  }, [paused, busy, collapsed]);
  useEffect(() => {
    if (list.current && !collapsed) list.current.scrollTop = list.current.scrollHeight;
  }, [messages, notice, error, busy, collapsed]);
  function send(resume = false) {
    const value = resume ? '请继续' : text.trim();
    if (busy || !model || !value) return;
    const controls = new PageControls();
    lastFailure.current = '';
    task.current = { controls, abort: new AbortController(), initial: controls.read().page, steps: 0 };
    setNotice('');
    setPaused(false);
    void sendMessage({ text: value });
    if (!resume) setText('');
  }
  function interrupt() {
    task.current?.abort.abort();
    task.current = null;
    void stop();
    setPaused(false);
    setNotice('已停止后续操作，已提交的修改和仿真任务保留。');
  }
  useEffect(() => {
    if (!busy) return;
    const manual = (e: Event) => {
      if (e.isTrusted && e.target instanceof Element && e.target.closest('.app')) interrupt();
    };
    document.addEventListener('pointerdown', manual, true);
    document.addEventListener('keydown', manual, true);
    return () => {
      document.removeEventListener('pointerdown', manual, true);
      document.removeEventListener('keydown', manual, true);
    };
  });

  const steps = task.current?.steps ?? 0;
  return <FloatingChat collapsed={collapsed} onToggle={() => setCollapsed(!collapsed)} heading={<>
    <strong>网页助手</strong>
    {busy ? <Progress key={steps} steps={steps} /> : <span>{paused ? '已暂停' : '仅操作界面'}</span>}
  </>} actions={busy ? <button type="button" className="chat-stop" onClick={interrupt}>停止</button>
    : paused && <button type="button" ref={resumeButton} className="chat-resume" onClick={() => send(true)}>继续</button>}>
    <div className="chat-meta">{model || 'Claude'}
      <button type="button" disabled={busy || !messages.length} onClick={() => {
        setMessages([]); clearError(); setNotice(''); setPaused(false); task.current = null;
      }}>清空</button>
    </div>
    <div className="chat-list" ref={list} role="log">
      {!messages.length && <div className="chat-start">
        <strong>想在页面上做什么？</strong>
        <p>描述目标后，助手会直接点击、填写和查看当前网页。手动操作工作区可随时接管。</p>
        <p>可见控件及按需截取的三维视口将发送给 Claude。</p>
      </div>}
      {messages.map(message => <div key={message.id} className={'chat-message ' + message.role}>
        {message.parts.map((p, i) => {
          if (p.type === 'text') return <div key={i}>{p.text}</div>;
          if (!isToolUIPart(p) || p.state !== 'output-available') return null;
          const r = p.output as Receipt;
          return <div key={i} className="chat-tool">{r.error ? <span className="chat-error">{r.error}</span>
            : '✓ ' + (r.done?.join(' · ') || '等待界面更新')}</div>;
        })}
      </div>)}
      {(notice || error) && <p className={paused ? 'chat-paused' : 'chat-error'} role="alert">{notice || error?.message}</p>}
    </div>
    <div className="chat-composer">
      <textarea ref={composer} aria-label="建模要求" placeholder="输入建模要求…" rows={3} maxLength={8000} value={text}
        onChange={e => setText(e.target.value)} onKeyDown={e => {
          if (e.key === 'Enter' && !e.shiftKey && !e.nativeEvent.isComposing && e.keyCode !== 229) {
            e.preventDefault(); send();
          }
        }} />
      <div className="chat-buttons"><span>Shift + Enter 换行</span>
        <button className="chip primary" disabled={busy || !model || !text.trim()} onClick={() => send()}>发送</button>
      </div>
    </div>
  </FloatingChat>;
}
