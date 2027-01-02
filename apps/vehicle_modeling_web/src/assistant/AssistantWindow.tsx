import { useEffect, useLayoutEffect, useRef, useState, type PointerEvent } from 'react';
import { createPortal } from 'react-dom';

import { modelTitle, describeAction, recordedSteps, type Entry } from './assistant_protocol.ts';
import type { PageActivity } from './page_actions.ts';
import { modal, pageTitle, readPage } from './page_reading.ts';
import { useAssistant } from './use_assistant.ts';
import './assistant.css';

function Mark() {
  return <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.8" aria-hidden="true">
    <path d="m10.5 6-5 10m8.5-10 5 10m-12.5 2H17M6 16l4-3m4 0 4 3" />
    <circle cx="12" cy="4" r="2.5" /><circle cx="4.5" cy="18.5" r="2.5" />
    <circle cx="19.5" cy="18.5" r="2.5" /><circle cx="12" cy="12" r="2.2" />
  </svg>;
}

const stepNames = {
  click: '点击', fill: '填写', select: '选择', press: '按键', hover: '悬停',
  read: '读页', find: '查找', scroll: '滚动', wait: '等待',
};
const stepStatus = { done: '已执行', unknown: '未确认', failed: '未通过', skipped: '未执行', waiting: '等待计算' };

function Transcript({ entries }: { entries: Entry[] }) {
  const turns: Entry[][] = [];
  for (const entry of entries) {
    if (!turns.length || entry.kind === 'user' || entry.kind === 'job') turns.push([]);
    turns.at(-1)!.push(entry);
  }
  return turns.map((turn, index) => {
    const steps = turn.flatMap(e => 'steps' in e ? e.steps : []);
    return <div className="ai-turn" key={index}>
      {turn.map((entry, i) => entry.kind === 'user' ? <p className="ai-question" key={i}>{entry.text}</p> :
        entry.kind === 'error' ? <p className="ai-notice" key={i}>{entry.text}</p> :
        entry.kind === 'answer' && entry.text ? <p className="ai-reply" key={i}>{entry.text}</p> : null)}
      <details className="ai-trace">
        <summary>Activity <span className="zh">操作记录</span>
          {steps.length > 0 && <span className="ai-count">{steps.length} <span className="zh">步</span></span>}
        </summary>
        {turn.map((entry, i) => <div key={i}>
          {entry.kind === 'answer' && <details>
            <summary>Request <span className="zh">请求与用量</span> · {entry.ms} ms</summary>
            {entry.usage && <p>Input 输入 {entry.usage.input} · Output 输出 {entry.usage.output}<br />
              Cached 缓存读取 {entry.usage.cached} · Written 写入 {entry.usage.written ?? '—'}</p>}
            {entry.call && <pre>{entry.call.actions.map(describeAction).join('\n')}</pre>}
          </details>}
          {recordedSteps(entry).map((step, j) =>
            <details key={j} data-state={step.status}>
              <summary>{step.action.op} <span className="zh">{stepNames[step.action.op]}</span> · {step.target.split(' / ').at(-1)}
                {step.action.value && ' → ' + step.action.value}
                {step.status !== 'done' && ` · ${step.status} ${stepStatus[step.status]}`}</summary>
              <pre>{step.status} {stepStatus[step.status]} · {step.ms} ms{'\n'}{step.target}{'\n'}{step.detail}</pre>
            </details>)}
          {'page' in entry && <details>
            <summary>Page sent <span className="zh">已发送的页面</span></summary>
            <pre>{entry.page}</pre>
          </details>}
        </div>)}
      </details>
    </div>;
  });
}

function move(panel: HTMLElement, x: number, y: number) {
  panel.style.left = Math.max(0, Math.min(x, innerWidth - panel.offsetWidth)) + 'px';
  panel.style.top = Math.max(0, Math.min(y, innerHeight - panel.offsetHeight)) + 'px';
  panel.style.right = panel.style.bottom = 'auto';
}

function drag(event: PointerEvent<HTMLElement>) {
  if (event.button !== 0 || (event.target as Element).closest('button')) return;
  const bar = event.currentTarget;
  const panel = bar.parentElement!;
  const dx = event.clientX - panel.offsetLeft;
  const dy = event.clientY - panel.offsetTop;
  bar.setPointerCapture(event.pointerId);
  bar.onpointermove = e => move(panel, e.clientX - dx, e.clientY - dy);
  bar.onlostpointercapture = () => { bar.onpointermove = null; };
}

const examples = [
  ['Select the body in a new single-body project', '从单个刚体开始，选中刚体 body'],
  ['Open the double pendulum and compute', '打开双摆，开始计算'],
  ['Describe the current page', '介绍当前页面，可以做什么？'],
];

export function AssistantWindow({ activity }: { activity: PageActivity }) {
  // showModal makes everything outside the dialog inert. Move one portal
  // container, without remounting the chat or becoming part of a form.
  const [host] = useState(() => {
    const element = document.createElement('div');
    element.dataset.assistantWindow = '';
    return element;
  });
  const [open, setOpen] = useState(false);
  const [title, setTitle] = useState('');
  const [preview, setPreview] = useState('');
  const box = useRef<HTMLDivElement>(null);
  const transcript = useRef<HTMLDivElement>(null);
  const editor = useRef<HTMLTextAreaElement>(null);

  function reveal(el: HTMLElement) {
    const panel = box.current;
    if (!panel) return;
    const a = panel.getBoundingClientRect();
    const b = el.getBoundingClientRect();
    if (a.left < b.right && a.right > b.left && a.top < b.bottom && a.bottom > b.top) {
      move(panel, b.left < innerWidth / 2 ? innerWidth - a.width - 16 : 16, a.top);
    }
  }

  useLayoutEffect(() => {
    const attach = () => {
      const layer = modal() ?? document.body;
      if (host.parentElement !== layer) layer.append(host);
      setTitle(pageTitle());
    };
    attach();
    const observer = new MutationObserver(events => {
      if (events.some(e => !host.contains(e.target))) attach();
    });
    observer.observe(document.body, { childList: true, subtree: true, attributes: true, attributeFilter: ['open', 'data-page-title'] });
    return () => { observer.disconnect(); host.remove(); };
  }, [host]);

  useLayoutEffect(() => {
    const panel = box.current;
    if (!panel) return;
    const fit = () => {
      if (panel.style.left) move(panel, panel.offsetLeft, panel.offsetTop);
    };
    const observer = new ResizeObserver(fit);
    observer.observe(panel);
    window.addEventListener('resize', fit);
    return () => { observer.disconnect(); window.removeEventListener('resize', fit); };
  }, []);

  const chat = useAssistant(activity, reveal);
  const { entries, selected, draft, progress, paused } = chat;
  useEffect(() => {
    if (transcript.current && !preview) transcript.current.scrollTop = transcript.current.scrollHeight;
  }, [entries, chat.delta, open, preview]);

  function send() {
    if (!draft.trim() || (progress && !chat.canAsk)) return;
    setPreview('');
    void chat.send();
  }
  const stop = <button type="button" className="ai-stop" onClick={chat.stop}
    title="Stop the assistant without cancelling the computation · 停止助手，不取消计算">
    <svg width="14" height="14" viewBox="0 0 16 16" stroke="currentColor" fill="none" strokeWidth="1.5" aria-hidden="true">
      <circle cx="8" cy="8" r="6.5" /><path d="m5.5 5.5 5 5m0-5-5 5" />
    </svg>Stop assistant <span className="zh">停止助手</span>
  </button>;
  const heading = <><Mark /> AI assistant <span className="zh">建模助手</span></>;
  return createPortal(<div ref={box} className={'ai-window' + (open ? '' : ' ai-compact')}
    role="region" aria-label="AI assistant 建模助手" onKeyDown={event => {
      event.stopPropagation();
      if (event.key === 'Escape') { event.preventDefault(); if (preview) setPreview(''); else setOpen(false); }
      if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 's') event.preventDefault();
    }}>
    {!open && <div className="ai-launch">
      <button type="button" onClick={() => setOpen(true)}>{heading}
        {progress ? chat.fraction === undefined ? <i className="ai-busy" /> : Math.floor(chat.fraction * 100) + '%' : paused ? 'Ⅱ' : null}
      </button>
      {progress && stop}
    </div>}
    <div className="ai-bar" onPointerDown={drag}>
      <span className="ai-grip" aria-hidden="true" />{heading}
      <button type="button" className="ai-export" onClick={chat.download} disabled={!entries.length}
        title="Export conversation · 导出对话">Export <span className="zh">导出</span></button>
      <button type="button" aria-label="New chat 新对话" title="New chat · 新对话" disabled={!!progress}
        onClick={() => { setPreview(''); chat.newChat(); }}>＋</button>
      <button type="button" aria-label="Collapse 收起" title="Collapse · 收起" onClick={() => setOpen(false)}>−</button>
    </div>
    <div className="ai-context">
      <select aria-label="Model 型号" disabled={!selected || !!progress} value={selected?.provider ?? ''}
        title={selected && modelTitle(selected)}
        onChange={event => { setPreview(''); chat.newChat(chat.models.find(m => m.provider === event.target.value)); }}>
        {!selected && <option value="">Not configured · 未配置</option>}
        {chat.models.map(m => <option key={m.provider} value={m.provider}>{modelTitle(m)}</option>)}
      </select>
      <span title={title}>{title}</span>
    </div>
    {chat.warning && <p className="ai-notice" role="alert">{chat.warning}</p>}
    <div className="ai-scroll" ref={transcript}>
      {preview ? <><strong>Current page <span className="zh">当前页面读数</span></strong><pre>{preview}</pre></> :
        entries.length === 0 && !progress ? <div className="ai-welcome">
          <h2>Where to start? <span className="zh">想从哪里开始？</span></h2>
          <p>I can read and operate this page.<br /><span className="zh">我可以查看当前页面，也可以直接操作。</span></p>
          {examples.map(([en, zh]) => <button key={en} type="button" onClick={() => {
            chat.setDraft(zh!); editor.current?.focus();
          }}><span>{en}<span className="zh">{zh}</span></span><b>→</b></button>)}
          <p className="ai-hint">{selected ?
            <>Messages and page text go to {selected.model} and are recorded on this server. I can overwrite and delete.<br />
              <span className="zh">发送后，对话和页面文字将交给所选模型并在本服务记录。助手可直接覆盖和删除。</span></> :
            <>Configure the assistant on the server.<br /><span className="zh">请在服务端配置模型和记录目录。</span></>}
          </p>
        </div> : <>
          <Transcript entries={entries} />
          {chat.delta && <p>{chat.delta}</p>}
        </>}
    </div>
    {progress && <div className="ai-status" role="status">
      {chat.fraction === undefined && <i className="ai-busy" />}{chat.delta ? 'Replying · 正在回答' : progress}
      {chat.fraction !== undefined && <progress aria-label="Computation progress 计算进度" value={chat.fraction} />}
    </div>}
    {paused && !progress && <div className="ai-status">
      {paused === 'takeover' ? <>Paused <span className="zh">已接管</span></> : <>Stopped <span className="zh">已停止</span></>}
      <button type="button" onClick={() => { setPreview(''); void chat.send('请重读页面，根据已完成的步骤继续。'); }}>Continue <span className="zh">继续</span></button>
    </div>}
    <div className="ai-compose">
      <textarea aria-label="Message 消息" rows={2} ref={editor} value={draft}
        placeholder={chat.canAsk ? 'Ask while computing · 计算中也可以提问…' : 'Ask or give a task · 输入问题或任务…'}
        onChange={event => chat.setDraft(event.target.value)} onKeyDown={event => {
          if (event.key === 'Enter' && !event.shiftKey && !event.nativeEvent.isComposing) { event.preventDefault(); send(); }
        }} />
      <div>
        <button type="button" aria-pressed={!!preview} onClick={() => setPreview(preview ? '' : readPage().page)}
          aria-label={preview ? 'Back to chat 返回对话' : 'Page reading 查看页面读数'}>
          {preview ? <>Back to chat <span className="zh">返回对话</span></> :
            chat.canAsk ? <>Read <span className="zh">读页</span></> :
            <>Page reading <span className="zh">查看页面读数</span></>}
        </button>
        {progress && stop}
        {(!progress || chat.canAsk) && <button type="button" className="ai-send" disabled={!selected || !draft.trim()}
          aria-label="Send 发送" title="Send · 发送" onClick={send}>↑</button>}
      </div>
    </div>
  </div>, host);
}
