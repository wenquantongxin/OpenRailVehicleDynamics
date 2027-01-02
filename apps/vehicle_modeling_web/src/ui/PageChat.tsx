import { useChat } from '@ai-sdk/react';
import { DefaultChatTransport, isToolUIPart, lastAssistantMessageIsCompleteWithToolCalls, type UIMessage } from 'ai';
import { useEffect, useRef, useState, type ReactNode } from 'react';

import { PageControls } from '../agent/page_controls.ts';
import { FloatingChat } from './FloatingChat.tsx';
import { ToolbarIcon } from './ToolbarIcon.tsx';

type Receipt = { page: string; done?: string[]; error?: string; jpeg?: string };
const limit = 30;

const guides = {
  start: {
    title: '想搭一个什么模型？',
    hint: '描述机构和想看的运动，无需先选模板。',
    placeholder: '例如，做一个带弹簧的四连杆…',
    examples: [
      ['overview', '搭一个单摆，仿真 5 秒并回放', '从一个自由立方体开始，用转动铰将一条上棱固定在空间中，从静止释放。检查装配，仿真 5 秒并播放动画。不要保存工程。'],
      ['run', '运行双摆示例，比较两组运动', '从双摆示例新建，仿真 5 秒并播放动画。观察两组双摆的运动有什么不同，不要保存。'],
      ['info', '帮我选一个轨道车辆示例', '比较页面上的刚性轮对和独立旋转车轮车辆示例。分别适合研究什么？只解释，不打开工程。'],
    ],
  },
  model: {
    title: '想了解或调整什么？',
    hint: '想改参数，请写明部件、数值和单位。',
    placeholder: '例如，解释选中部件的作用…',
    examples: [
      ['overview', '介绍当前模型的组成和连接关系', '介绍当前模型的组成和连接关系。只解释，不修改参数，不运行仿真。'],
      ['passed', '检查装配，解释提醒', '查看当前工程的装配检查，指出需要注意的部件和建议的处理方法。先不要修改。'],
      ['run', '运行仿真并查看运动曲线', '先检查装配和仿真时长，检查通过后按当前设置运行一次仿真。打开本次结果，显示一条能反映运动的曲线。'],
    ],
  },
  noRuns: {
    title: '还没有运行记录',
    hint: '返回建模页，打开工程并运行仿真。已有结果也可以从左侧“打开目录”载入。',
    placeholder: '例如，第一次仿真该怎么做？',
    examples: [['info', '了解第一次仿真的步骤', '请说明如何从新建工程开始，完成第一次仿真并查看结果。只解释，不操作。']],
  },
  chooseRun: {
    title: '先选一条运行记录',
    hint: '在左侧“运行记录”中选择要查看的那次仿真。选好后就能找曲线、读游标或回放。',
    placeholder: '例如，打开最近一次仿真的结果…',
    examples: [['open', '查看有哪些运行记录', '列出当前能看到的运行记录及其工程名称。先不要打开。']],
  },
  results: {
    title: '想看哪段运动？',
    hint: '指定部件、物理量或时刻，无需重新仿真。',
    placeholder: '例如，把游标移到 1 秒，读出当前数值…',
    examples: [
      ['results', '找一条位移曲线', '在当前运行记录中找一条位移曲线并显示，告诉我对象、方向和单位。'],
      ['run', '播放动画，在中途暂停', '播放当前记录的三维动画，在运动中暂停。告诉我画面中发生了什么。'],
      ['info', '解释采样时刻和帧时刻', '解释曲线采样时刻和三维回放帧时刻各指什么，为什么可能不同。不要改变游标。'],
    ],
  },
  definition: {
    title: '想查哪项定义？',
    hint: '这里编辑的是共享定义。要运行仿真，请先打开使用它的工程。',
    placeholder: '例如，解释各部件的连接关系…',
    examples: [['overview', '查看组成和连接关系', '介绍这份定义的组成和连接关系，只解释，不修改。']],
  },
  dialog: {
    title: '需要解释这个窗口吗？',
    hint: '填写或关闭当前窗口后，可以继续建模。拿不准时，先问问各个选项的作用。',
    placeholder: '例如，哪个选项会保留我的修改？',
    examples: [['info', '解释窗口中的选项', '解释当前窗口中的选项和各自的影响，不填写也不点击。']],
  },
} as const;
type Page = keyof typeof guides;

function Welcome({ page, onPick }: { page: Page; onPick: (prompt: string) => void }) {
  const guide = guides[page];
  return <div className="assistant-welcome">
    {page === 'start' && <svg className="assistant-sketch" viewBox="0 0 300 100" fill="none" aria-hidden="true">
      <defs>
        <pattern id="chat-dots" width="12" height="12" patternUnits="userSpaceOnUse">
          <circle cx="6" cy="6" r=".85" fill="#9bb7bb"/>
        </pattern>
      </defs>
      <path fill="url(#chat-dots)" opacity=".58" d="M0 0H300V100H0Z"/>
      <g stroke="#8daab2" strokeWidth="1.2" strokeDasharray="3 4">
        <path d="M42 78h213M51 80a51 51 0 0 1 72-47M169 66a58 58 0 0 1 79-44"/>
      </g>
      <g strokeLinecap="round" strokeWidth="11">
        <path stroke="#243c52" d="m78 78 26-44m119 44-42-57"/>
        <path stroke="#0d9281" d="m104 34 77-13"/>
      </g>
      <path stroke="#24877a" strokeWidth="1.8" strokeLinejoin="round"
        d="m104 34 26 10 6-5 2 13 10-9 2 13 10-9 2 13 10-9 2 13 7-2 42 16"/>
      <g fill="#fff" stroke="#253f54" strokeWidth="3">
        <circle cx="78" cy="78" r="6"/><circle cx="104" cy="34" r="6"/>
        <circle cx="181" cy="21" r="6"/><circle cx="223" cy="78" r="6"/>
      </g>
      <path stroke="#253f54" strokeWidth="1.6" strokeLinecap="round" d="M67 85h22m123 0h22"/>
    </svg>}
    <h2>{guide.title}</h2>
    <p>{guide.hint}</p>
    <strong className="assistant-examples-title">点示例填入草稿，发送后执行</strong>
    <div className="assistant-ideas">
      {guide.examples.map(([icon, label, prompt]) => <button key={label} type="button" onClick={() => onPick(prompt)}>
        <ToolbarIcon name={icon} />{label}
        <svg width="15" height="15" viewBox="0 0 16 16" stroke="currentColor" strokeWidth="1.5" fill="none" aria-hidden="true">
          <path d="M4 3.5h8.5V12m0-8.5-9 9"/>
        </svg>
      </button>)}
    </div>
  </div>;
}

// Only format text, never interpret model output as HTML or interactive controls.
function inline(text: string) {
  return text.split(/(\*\*[^*\n]+\*\*|`[^`\n]+`)/g).map((chunk, i) =>
    i % 2 === 0 ? chunk : chunk[0] === '*' ? <strong key={i}>{chunk.slice(2, -2)}</strong> : <code key={i}>{chunk.slice(1, -1)}</code>);
}

function Reply({ text }: { text: string }) {
  return text.trim().split(/\n\s*\n/).map((block, i) => {
    const lines = block.trim().split('\n');
    const cells = (line: string) => line.trim().slice(1, -1).split('|').map(cell => cell.trim());
    if (lines.length > 2 && lines.every(line => /^\s*\|.*\|\s*$/.test(line)) &&
        cells(lines[1]!).every(cell => /^:?-+:?$/.test(cell))) {
      return <div key={i} className="reply-table"><table>
        <thead><tr>{cells(lines[0]!).map((cell, j) => <th key={j}>{inline(cell)}</th>)}</tr></thead>
        <tbody>{lines.slice(2).map((line, row) => <tr key={row}>
          {cells(line).map((cell, j) => <td key={j}>{inline(cell)}</td>)}
        </tr>)}</tbody>
      </table></div>;
    }
    return <div key={i}>{inline(block.replace(/^#{1,4} (.+)$/gm, '**$1**').replace(/^[*-] /gm, '• '))}</div>;
  });
}

function Message({ message }: { message: UIMessage }) {
  const content: ReactNode[] = [];
  let actions: string[] = [];
  const flush = () => {
    if (!actions.length) return;
    content.push(actions.length === 1 ?
      <div key={content.length} className="assistant-actions single"><ToolbarIcon name="passed"/>{actions[0]}</div> :
      <details className="assistant-actions" key={content.length}>
      <summary><ToolbarIcon name="passed"/>{`已执行 ${actions.length} 项操作`}</summary>
      {actions.map((label, i) => <div key={i}>{label}</div>)}
    </details>);
    actions = [];
  };
  for (const part of message.parts) {
    if (part.type === 'text' && part.text.trim()) {
      flush();
      content.push(message.role === 'user' ? part.text : <Reply key={content.length} text={part.text}/>);
    } else if (isToolUIPart(part) && part.state === 'output-available') {
      const receipt = part.output as Receipt;
      if (receipt.error) {
        flush();
        content.push(<div className="chat-error" key={content.length}>{receipt.error}</div>);
      } else actions.push(...(receipt.done?.length ? receipt.done : ['等待界面更新']));
    }
  }
  flush();
  return <div className={'chat-message ' + message.role}>{content}</div>;
}

function Progress({ steps, start }: { steps: number; start: number }) {
  const [seconds, setSeconds] = useState(() => Math.floor((Date.now() - start) / 1000));
  useEffect(() => {
    const timer = window.setInterval(() => setSeconds(Math.floor((Date.now() - start) / 1000)), 1000);
    return () => clearInterval(timer);
  }, [start]);
  return <span className="chat-progress" role="status">
    {seconds < 5 ? '正在操作' : '等待模型 ' + seconds + ' s'} · {steps}/{limit}
  </span>;
}

export default function PageChat({ page, collapsed, onToggle }: { page: Page; collapsed: boolean; onToggle: () => void }) {
  const [model, setModel] = useState('');
  const [text, setText] = useState('');
  const [notice, setNotice] = useState('');
  const [paused, setPaused] = useState(false);
  const [showExamples, setShowExamples] = useState(false);
  const picked = useRef('');
  const composer = useRef<HTMLTextAreaElement>(null);
  const resumeButton = useRef<HTMLButtonElement>(null);
  const list = useRef<HTMLDivElement>(null);
  const task = useRef<{ controls: PageControls; abort: AbortController; initial: string; steps: number; start: number } | null>(null);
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
      t.start = Date.now();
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
    if (list.current && !collapsed) list.current.scrollTop = messages.length || notice || error ? list.current.scrollHeight : 0;
  }, [messages, notice, error, busy, collapsed, showExamples, page]);
  function send(resume = false) {
    const value = resume ? '请继续' : text.trim();
    if (busy || !model || !value) return;
    const controls = new PageControls();
    lastFailure.current = '';
    task.current = { controls, abort: new AbortController(), initial: controls.read().page, steps: 0, start: Date.now() };
    setNotice('');
    setPaused(false);
    setShowExamples(false);
    void sendMessage({ text: value });
    if (!resume) { setText(''); picked.current = ''; }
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

  const active = busy && task.current;
  return <FloatingChat collapsed={collapsed} onToggle={onToggle}
    status={active ? <Progress key={active.steps} steps={active.steps} start={active.start}/> : paused ? <span>已暂停</span> :
      collapsed && messages.length ? (notice || error ? '查看提示' : '查看对话') : null}
    actions={busy ? <button type="button" className="chat-stop" onClick={interrupt}>停止</button>
    : paused && <button type="button" ref={resumeButton} className="chat-resume" onClick={() => send(true)}>继续</button>}>
    <div className={'assistant-meta' + (model ? ' configured' : '')}>
      <span title={model}>{model.replace(/^claude-(opus|sonnet|haiku)-(\d+)-(\d+)/i,
        (_, name: string, major: string, minor: string) => `Claude ${name[0]!.toUpperCase() + name.slice(1)} ${major}.${minor}`) || 'Claude'}</span>
      {messages.length > 0 && <>
        <button type="button" disabled={busy} aria-expanded={showExamples} onClick={() => setShowExamples(!showExamples)}>
          {showExamples ? '收起示例' : '看示例'}
        </button>
        <button type="button" disabled={busy} onClick={() => {
          setMessages([]); clearError(); setNotice(''); setPaused(false); task.current = null;
          setShowExamples(false);
        }}>清空对话</button>
      </>}
    </div>
    <div className="chat-list" ref={list} role="log">
      {messages.map(message => <Message key={message.id} message={message} />)}
      {(!messages.length || showExamples) && <Welcome page={page} onPick={value => {
        // Replace the previous example only while it is still untouched.
        const prefix = picked.current && text.endsWith(picked.current) ? text.slice(0, -picked.current.length) : text;
        const draft = (prefix && !prefix.endsWith('\n') ? prefix + '\n' : prefix) + value;
        if (draft.length > 8000) { setNotice('草稿已接近 8000 字上限，请先缩短内容。'); return; }
        picked.current = value;
        setText(draft);
        setShowExamples(false);
        composer.current?.focus();
      }}/>}
      {(notice || error) && <p className={paused ? 'chat-paused' : 'chat-error'} role="alert">{notice || error?.message}</p>}
    </div>
    {!messages.length && <p className="assistant-privacy">Claude 会读取页面控件，按需查看三维视图，并按要求操作。点击工作区可接管。</p>}
    <div className="assistant-composer">
      <textarea ref={composer} aria-label="建模要求" placeholder={guides[page].placeholder} rows={text ? 4 : 2} maxLength={8000} value={text}
        onChange={e => { picked.current = ''; setText(e.target.value); }} onKeyDown={e => {
          if (e.key === 'Enter' && !e.shiftKey && !e.nativeEvent.isComposing && e.keyCode !== 229) {
            e.preventDefault(); send();
          }
        }} />
      <div className="chat-buttons"><span>{busy ? '点击工作区可接管' : 'Enter 发送 · Shift + Enter 换行'}</span>
        <button aria-label="发送" title="发送 (Enter)" disabled={busy || !model || !text.trim()} onClick={() => send()}>
          <svg width="18" height="18" viewBox="0 0 18 18" stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" fill="none" aria-hidden="true">
            <path d="M9 15V3M3.5 8.5 9 3l5.5 5.5"/>
          </svg>
        </button>
      </div>
    </div>
  </FloatingChat>;
}
