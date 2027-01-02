import { useEffect, useRef, useState } from 'react';

import { askAssistant, interrupt } from './assistant_connection.ts';
import { recordText, recordTitle, type AssistantEvent, type Entry, type Input, type ModelChoice } from './assistant_protocol.ts';
import { PageActivity, performActions } from './page_actions.ts';
import { assistantSelector, readPage } from './page_reading.ts';

export function useAssistant(activity: PageActivity, reveal: (el: HTMLElement) => void) {
  const [models, setModels] = useState<ModelChoice[]>([]);
  const [selected, setSelected] = useState<ModelChoice>();
  const [entries, setEntries] = useState<Entry[]>([]);
  const [progress, setProgress] = useState('');
  const [paused, setPaused] = useState(false);
  const [draft, setDraft] = useState('');
  const [delta, setDelta] = useState('');
  const [warning, setWarning] = useState('');
  const [hidden, setHidden] = useState(document.hidden);
  const running = useRef<AbortController | null>(null);
  const conversation = useRef<string>(undefined);
  const performed = useRef(new Set<string>());

  useEffect(() => {
    const controller = new AbortController();
    fetch('/api/assistant', { signal: controller.signal }).then(async response => {
      const given: ModelChoice[] = await response.json();
      setModels(given);
      setSelected(given[0]);
    }).catch(() => { if (!controller.signal.aborted) setWarning('Connection failed · 无法读取助手配置'); });
    return () => { controller.abort(); running.current?.abort(); };
  }, []);

  useEffect(() => {
    let orbit: { x: number; y: number } | null = null;
    let dragged = false;
    function down(event: PointerEvent) {
      if (!event.isTrusted || !(event.target instanceof Element) || event.target.closest(assistantSelector)) return;
      activity.gestures.add(event.pointerId);
      orbit = event.target instanceof HTMLCanvasElement ? { x: event.clientX, y: event.clientY } : null;
      dragged = false;
    }
    function up(event: PointerEvent) {
      activity.gestures.delete(event.pointerId);
      dragged = !!orbit && Math.hypot(event.clientX - orbit.x, event.clientY - orbit.y) > 4;
      orbit = null;
    }
    function takeOver(event: MouseEvent | KeyboardEvent) {
      if (!event.isTrusted || !running.current || !(event.target instanceof Element) || event.target.closest(assistantSelector)) return;
      if (event.type === 'click' && dragged && event.target instanceof HTMLCanvasElement) return;
      if (event instanceof KeyboardEvent && ['Control', 'Shift', 'Alt', 'Meta'].includes(event.key)) return;
      setPaused(true);
      running.current.abort();
    }
    const visibility = () => {
      if (document.hidden) activity.gestures.clear();
      setHidden(document.hidden);
    };
    const listeners = new AbortController();
    const capture = { signal: listeners.signal, capture: true };
    window.addEventListener('pointerdown', down, capture);
    window.addEventListener('pointerup', up, capture);
    window.addEventListener('pointercancel', up, capture);
    window.addEventListener('keydown', takeOver, capture);
    window.addEventListener('click', takeOver, capture);
    document.addEventListener('visibilitychange', visibility, capture);
    return () => listeners.abort();
  }, [activity]);

  function newChat(next = selected) {
    if (running.current) return;
    conversation.current = undefined;
    performed.current.clear();
    setSelected(next);
    setEntries([]);
    setPaused(false);
    setWarning('');
    setDraft('');
  }

  function download() {
    if (!selected) return;
    const content = recordTitle(selected) + entries.map(recordText).join('');
    const link = document.createElement('a');
    link.download = `ORVD-${conversation.current ?? 'conversation'}.txt`;
    link.href = URL.createObjectURL(new Blob([content], { type: 'text/plain;charset=utf-8' }));
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  async function send(message = draft.trim()) {
    if (!selected || !message || running.current) return;
    const controller = new AbortController();
    const { signal } = controller;
    running.current = controller;
    setPaused(false);
    setProgress('Reading · 正在读页');
    setDraft('');
    const append = (entry: Entry) => setEntries(previous => [...previous, entry]);
    let sent = false;
    let pending: Input | undefined;
    let exchange: string | undefined;
    const receive = (event: AssistantEvent) => {
      if (event.type === 'start') {
        conversation.current = event.conversation;
        exchange = event.exchange;
      }
      if (event.type === 'warning') setWarning(event.text);
      if (event.type === 'delta') setDelta(text => text + event.text);
      if (event.type === 'record') {
        if (event.entry.kind === 'user') sent = true;
        if (event.entry.kind === 'error') setDraft(current => current || message);
        if (event.entry.kind === 'user' || event.entry.kind === 'result') pending = undefined;
        setDelta('');
        append(event.entry);
      }
    };
    try {
      await activity.settled(signal);
      let reading = readPage();
      let input: Input = { kind: 'user', text: message, page: reading.page };
      for (;;) {
        pending = input;
        setProgress('Waiting · 等待模型回复');
        const stopped = input.kind === 'result' && input.stopped;
        const call = await askAssistant({ provider: selected.provider, input, conversation: conversation.current },
          stopped ? AbortSignal.timeout(5000) : signal, receive);
        exchange = undefined;
        if (!call || stopped) break;
        if (performed.current.has(call.id)) throw new Error('Duplicate request · 重复动作未执行');
        performed.current.add(call.id);
        const result = await performActions(reading, call.actions, activity, signal, (label, el) => {
          if (el) reveal(el);
          setProgress('Acting · 正在操作 ' + label);
        });
        reading = result.reading;
        input = { kind: 'result', call: call.id, steps: result.steps, page: reading.page, stopped: signal.aborted };
      }
    } catch (error) {
      if (exchange && signal.aborted) {
        await interrupt(exchange).catch(() => setWarning('Stop unconfirmed · 已在本页停止，服务端未确认中断'));
      }
      if (pending) append({ ...pending, time: new Date().toISOString() });
      const text = signal.aborted ? 'Interrupted · 已中断' : error instanceof TypeError
        ? 'Disconnected · 连接中断，请核对已完成的操作' : (error as Error).message;
      append({ kind: 'error', text, time: new Date().toISOString() });
      if (!sent) setPaused(false);
      if (!signal.aborted || !sent) setDraft(current => current || message);
    } finally {
      setDelta('');
      running.current = null;
      setProgress('');
    }
  }

  return { models, selected, entries, paused, draft, setDraft, delta, warning,
    progress: hidden && progress ? 'Paused · 等待页面回到前台' : progress,
    send, newChat, download, stop: () => running.current?.abort() };
}
