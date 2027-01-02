import { useEffect, useState, type CSSProperties, type PointerEvent, type ReactNode } from 'react';

type Box = { right: number; top: number; width: number; height: number; docked?: boolean };
const storageKey = 'orvd.page-chat.bounds';
const initial = (): Box => ({ right: 44, top: 116, width: 344, height: 454 });

function restore() {
  try {
    const box: Box = JSON.parse(localStorage.getItem(storageKey) ?? 'null');
    if (box && [box.right, box.top, box.width, box.height].every(Number.isFinite)) return box;
  } catch { /* Storage is optional. */ }
  return { ...initial(), docked: true };
}

function fit(box: Box): Box {
  const width = Math.min(innerWidth - 16, Math.max(308, box.width));
  const height = Math.min(innerHeight - 16, Math.max(316, box.height));
  return { width, height, right: Math.max(8, Math.min(box.right, innerWidth - width - 8)),
    top: Math.max(8, Math.min(box.top, innerHeight - height - 8)) };
}

function AssistantMark() {
  return <svg width="22" height="22" viewBox="0 0 24 24" fill="none" aria-hidden="true">
    <path d="M3 15.5 9 5l6.5 12 5-9" stroke="currentColor" strokeWidth="2.5" strokeLinecap="round" strokeLinejoin="round"/>
    <circle cx="9" cy="5" r="3.1" fill="currentColor"/><circle cx="15.5" cy="17" r="3.1" fill="#63e2bf"/>
  </svg>;
}

export function FloatingChat({ collapsed, onToggle, status, actions, children }: {
  collapsed: boolean; onToggle: () => void; status: ReactNode; actions: ReactNode; children: ReactNode;
}) {
  const [box, setBox] = useState(restore);
  useEffect(() => {
    const resize = () => setBox(previous => ({ ...previous }));
    window.addEventListener('resize', resize);
    return () => window.removeEventListener('resize', resize);
  }, []);
  const canDock = innerWidth >= 1280;
  const docked = !collapsed && canDock && box.docked;
  const bounds = fit(box);
  function place(next: Box) {
    setBox(next);
    try { localStorage.setItem(storageKey, JSON.stringify(next)); } catch { /* Optional. */ }
  }
  function drag(event: PointerEvent<HTMLElement>, resize = false) {
    if (event.button !== 0 || !event.isPrimary) return;
    event.preventDefault();
    const handle = event.currentTarget;
    const rect = handle.getBoundingClientRect();
    handle.setPointerCapture(event.pointerId);
    let next = box;
    handle.onpointermove = e => {
      const dx = e.clientX - event.clientX, dy = e.clientY - event.clientY;
      if (resize) {
        next = fit({ ...bounds, width: Math.min(bounds.width - dx, innerWidth - bounds.right - 8),
          height: Math.min(bounds.height + dy, innerHeight - bounds.top - 8) });
      } else {
        if (Math.abs(dx) + Math.abs(dy) < 3 && next === box) return;
        // When detaching a panel, keep the grabbed part of the title under the pointer.
        const right = docked ? innerWidth - rect.left - bounds.width : bounds.right;
        const top = docked ? rect.top : bounds.top;
        next = fit({ ...bounds, right: right - dx, top: top + dy });
      }
      setBox(next);
    };
    handle.onlostpointercapture = () => {
      handle.onpointermove = handle.onlostpointercapture = null;
      place(next);
    };
  }
  const mode = collapsed ? 'compact' : docked ? 'docked' : 'floating';
  const { right, ...size } = bounds;
  return <aside className={'modeling-chat page-chat ' + mode + (actions ? ' working' : '')} aria-label="AI 建模助手"
    style={mode === 'floating' ? { ...size, '--float-right': right + 'px' } as CSSProperties : undefined}>
    <header className="chat-header">
      {collapsed ? <button type="button" className="chat-launch" aria-label="展开 AI 建模助手" title="用自然语言建模、运行仿真或查看结果" aria-expanded="false" onClick={onToggle}>
        <AssistantMark />{status || 'AI 建模助手'}
        <svg width="14" height="14" viewBox="0 0 16 16" fill="none" aria-hidden="true"><path d="m4 6 4 4 4-4" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round"/></svg>
      </button> : <div className="chat-handle" title="拖动标题栏移动窗口，双击复位" onPointerDown={e => drag(e)} onDoubleClick={() => place(initial())}>
        <svg width="10" height="16" viewBox="0 0 10 16" fill="currentColor" aria-hidden="true">
          <path d="M1 2h2.5v2.5H1zm0 5h2.5v2.5H1zm0 5h2.5v2.5H1zM6 2h2.5v2.5H6zm0 5h2.5v2.5H6zm0 5h2.5v2.5H6z"/>
        </svg>
        <span className="chat-mark"><AssistantMark /></span>
        <div><strong>AI 建模助手</strong>{status}</div>
      </div>}
      {actions}
      {!collapsed && <>
        {canDock && <button type="button" className="chat-mode" title={docked ? '切换为悬浮窗' : '停靠右侧，留出建模区'}
          onClick={() => place({ ...box, docked: !docked })}>
          <svg width="16" height="16" viewBox="0 0 18 18" stroke="currentColor" strokeWidth="1.5" fill="none" aria-hidden="true">
            {docked ? <path d="M6.5 5V2.5H16v9.7h-2.5M2 6.5h9.5v9H2z"/> :
              <><rect x="1.5" y="2.5" width="15" height="13" rx="2"/><path d="M11 3v12"/></>}
          </svg>{docked ? '悬浮' : '停靠'}
        </button>}
        <button type="button" className="chat-toggle" aria-label="收起 AI 建模助手" aria-expanded="true" title="收起到顶栏" onClick={onToggle}>
          <svg width="14" height="14" viewBox="0 0 14 14" stroke="currentColor" strokeWidth="1.7" fill="none" aria-hidden="true">
            <path d="M2 7h10" strokeLinecap="round"/>
          </svg>收起
        </button>
      </>}
    </header>
    <div className="chat-body" hidden={collapsed}>{children}</div>
    {mode === 'floating' && <div className="chat-grip" title="拖动调整大小" onPointerDown={e => drag(e, true)} />}
  </aside>;
}
