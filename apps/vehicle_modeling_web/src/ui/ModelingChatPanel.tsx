import { useChat } from '@ai-sdk/react';
import { DefaultChatTransport, getToolName, isToolUIPart, lastAssistantMessageIsCompleteWithToolCalls } from 'ai';
import { useEffect, useRef, useState, type RefObject } from 'react';

import { WorkspaceTurn, staleMessage, workspaceContext, type ProposedEdit } from '../agent/workspace_tools.ts';
import type { PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import type { SessionState, VehicleEditingSession } from '../session/vehicle_editing_session.ts';
import type { ResultCurvesSession } from '../session/result_curves_session.ts';
import type { SetModelView } from './VehicleModelView.tsx';

interface Model { configured: boolean; provider: string; model: string; effort?: string }
interface Proposal { edit: ProposedEdit; callId: string; turn: WorkspaceTurn }
interface Props {
  session: VehicleEditingSession;
  results: ResultCurvesSession;
  showResults: () => void;
  state: SessionState;
  view: RefObject<SetModelView | null>;
  visible: boolean;
  onLocate: (subject: PropertySubject, property: string | null) => void;
}

const labels: Record<string, string> = {
  find_objects: '搜索对象', inspect_object: '读取属性', show_object: '定位对象',
  set_view: '调整三维视图', edit_property: '修改属性',
  attach_world_hinge: '建立世界转动铰', simulate_joint: '仿真与周期分析',
};
const maxSteps = 30;

function display(value: unknown) {
  return Array.isArray(value) ? '[' + value.join(', ') + ']' : String(value ?? '—');
}

function messageOf(error: unknown) {
  return error instanceof Error ? error.message : '操作失败。';
}

export default function ModelingChatPanel({ session, state, results, showResults, view, visible, onLocate }: Props) {
  const [model, setModel] = useState<Model>();
  const [input, setInput] = useState('');
  const [proposal, setProposal] = useState<Proposal | null>(null);
  const [applying, setApplying] = useState(false);
  const [notice, setNotice] = useState('');
  const list = useRef<HTMLDivElement>(null);
  const turn = useRef<WorkspaceTurn | null>(null);
  const steps = useRef(0);
  const submitting = useRef(false);
  const selection = workspaceContext(state).selection;
  useEffect(() => {
    const abort = new AbortController();
    fetch('/api/chat', { signal: abort.signal }).then(async response => {
      if (!response.ok) throw new Error(await response.text());
      setModel(await response.json());
    }).catch(error => { if (!abort.signal.aborted) setNotice(messageOf(error)); });
    return () => abort.abort();
  }, []);

  const { messages, sendMessage, addToolOutput, status, error, clearError, setMessages, stop } = useChat({
    transport: new DefaultChatTransport({ body: () => ({ context: turn.current?.initialContext }) }),
    sendAutomaticallyWhen: options => {
      if (!turn.current?.isCurrent(session.state) || !lastAssistantMessageIsCompleteWithToolCalls(options)) return false;
      if (++steps.current < maxSteps) return true;
      setNotice(`已达到本轮 ${maxSteps} 次操作上限。发送“请继续”可接着处理，已有对话和操作结果将保留。`);
      return false;
    },
    onToolCall: async ({ toolCall }) => {
      const active = turn.current;
      if (!active) return;
      const { toolName: tool, toolCallId, input } = toolCall;
      try {
        const output = await active.run(tool, input, view.current);
        if (turn.current !== active) return;
        if ('proposal' in output && output.proposal) {
          setProposal({ edit: output.proposal, callId: toolCallId, turn: active });
        } else {
          void addToolOutput({ tool, toolCallId, output });
        }
      } catch (cause) {
        if (turn.current === active) void addToolOutput({ tool, toolCallId, output: { error: messageOf(cause) } });
      }
    },
  });
  const busy = status === 'submitted' || status === 'streaming';
  const expired = proposal && !proposal.turn.isCurrent(state);
  const edit = proposal?.edit;
  useEffect(() => {
    if (visible && list.current) list.current.scrollTop = list.current.scrollHeight;
  }, [messages, proposal, visible, notice, error]);

  async function send() {
    const text = input.trim();
    if (!model?.configured || !text || busy || proposal || applying || submitting.current) return;
    submitting.current = true;
    try {
      await session.afterPendingActions();
      if (session.state.vehicle !== state.vehicle || session.state.failure || session.state.opening || session.state.choosingWhatToOpen) return;
      setNotice('');
      turn.current = new WorkspaceTurn(session, results);
      steps.current = 0;
      setInput('');
      await sendMessage({ text });
    } finally {
      submitting.current = false;
    }
  }

  async function resolveProposal(apply: boolean) {
    if (!proposal || applying || proposal.turn !== turn.current) return;
    setApplying(true);
    const { turn: active, callId: toolCallId, edit } = proposal;
    let output;
    try {
      output = apply ? await active.apply(edit) : expired ? { error: staleMessage } : { cancelled: true };
    } catch (cause) {
      output = { error: messageOf(cause) };
    }
    if (turn.current === active) {
      setProposal(null);
      void addToolOutput({ tool: edit.tool, toolCallId, output });
    }
    setApplying(false);
  }

  function interrupt() {
    turn.current = null;
    setProposal(null);
    void stop();
  }

  return (
    <section className="modeling-chat" aria-label="Chat 对话">
      <div className="chat-meta">
        <span>{model?.configured ? [model.provider, model.model, model.effort].filter(Boolean).join(' · ') : 'ORVD · 建模助手'}</span>
        <button type="button" disabled={busy || applying || !messages.length} onClick={() => {
          interrupt(); setMessages([]); clearError(); setNotice('');
        }}>Clear 清空</button>
      </div>
      <div className="chat-list" ref={list} role="log" aria-label="对话记录">
        {!messages.length && <div className="chat-start">
          <strong>当前工程</strong>
          <p>可查询参数、调整视角或修改数值。单刚体工程还可建立转动铰并测量摆动周期。建模和运行分别确认。</p>
          {model?.configured ? ['这个对象有哪些可编辑的参数？', '切换到侧视图，显示坐标系和质心。'].map(text =>
            <button type="button" key={text} onClick={() => setInput(text)}>{text}</button>) :
            model && <p className="chat-offline">尚未配置模型。请在本机服务端配置 Claude 或 GPT 并重启服务。手动建模仍可用。</p>}
        </div>}
        {messages.map(message => <div key={message.id} className={'chat-message ' + message.role}>
          {message.parts.map((part, i) => {
            if (part.type === 'text') return <div key={i}>{part.text}</div>;
            if (!isToolUIPart(part)) return null;
            const tool = getToolName(part);
            if (part.state === 'output-error') return <div key={i} className="chat-error">{part.errorText}</div>;
            if (part.state !== 'output-available') return null;
            const result = part.output as Record<string, unknown>;
            const motion = result.simulation as { meanPeriod_s: number | null; cycles: number; replay: boolean } | undefined;
            if (result.error) return <div key={i} className="chat-error">{String(result.error)}</div>;
            if (result.applied) return <div key={i} className="chat-change">
              <strong>已应用 · 版本 {String(result.revision)}</strong>
              <code>{String(result.id)}<br />{String(result.property)}</code>
              <b>{display(result.before)} → {display(result.after)}</b>
              <span>{result.check === 'passed' ? '检查通过' : result.check === 'failed' ? '检查未通过' : '未检查'}
                {result.stalePreview ? ' · 预览已过期' : ''}</span>
              {motion && <>
                <strong>{motion.meanPeriod_s === null ? '未测得完整周期' : motion.cycles + ' 个周期 · 平均 ' + motion.meanPeriod_s.toFixed(6) + ' s'}</strong>
                {state.job && state.job.job_id === result.jobId && state.job.result_directory === results.state.directory &&
                  <button type="button" className="chip" onClick={showResults}>{motion.replay ? '查看关节角与回放' : '查看关节角'}</button>}
              </>}
              {Array.isArray(result.issues) && result.issues.map((m, index) => <div key={index} className="chat-error">{String(m)}</div>)}
            </div>;
            return <div key={i} className="chat-tool">{result.cancelled ? '已取消修改' : '✓ ' + labels[tool]}</div>;
          })}
        </div>)}
        {edit && !applying && <div className="chat-change">
          <strong>{edit.label}</strong>
          {edit.tool === 'edit_property' ?
            <button type="button" className="chat-link" onClick={() => onLocate(edit.subject, edit.property)}>
              {edit.id}<br />{edit.property}</button> :
            <><code>{edit.id}</code><span>{edit.description}</span></>}
          <b>{display(edit.before)} → {display(edit.value)}</b>
          {expired && <span className="chat-error">{staleMessage}</span>}
          <div className="chat-buttons">
            {!expired && <button type="button" className="chip primary" disabled={busy} onClick={() => void resolveProposal(true)}>
              {edit.tool === 'simulate_joint' ? 'Run 运行' : 'Apply 应用'}</button>}
            <button type="button" className="chip" disabled={busy} onClick={() => void resolveProposal(false)}>{expired ? 'Dismiss 关闭' : 'Cancel 取消'}</button>
          </div>
        </div>}
        {(busy || applying) && <div className="chat-tool" role="status">{applying ?
          (edit?.tool === 'simulate_joint' ? '正在仿真并读取关节角…' : '正在应用并检查…') : '正在处理…'}</div>}
        {(error || notice) && <p className="chat-error" role="alert">{error?.message ?? notice}</p>}
      </div>
      <div className="chat-composer">
        <div className="chat-target">
          <span>选中</span>
          {selection && state.selection ? <button type="button" title={selection.id} onClick={() => onLocate(state.selection!, null)}>
            {selection.name}</button> : <span>无</span>}
        </div>
        <textarea rows={3} value={input} aria-label="建模要求" maxLength={8000} disabled={!model?.configured}
          placeholder="输入建模要求…" onChange={event => setInput(event.target.value)}
          onKeyDown={event => {
            if (event.key === 'Enter' && !event.shiftKey && !event.nativeEvent.isComposing && event.keyCode !== 229) {
              event.preventDefault(); void send();
            }
          }} />
        <div className="chat-buttons">
          <span>Shift + Enter 换行</span>
          {busy ? <button className="chip" type="button" onClick={interrupt}>Stop 停止</button> :
            <button type="button" className="chip primary" disabled={!model?.configured || !input.trim() || !!proposal || !!state.failure}
              onClick={() => void send()}>Send 发送</button>}
        </div>
      </div>
    </section>
  );
}
