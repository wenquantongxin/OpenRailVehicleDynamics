import { useEffect, useState, type PointerEvent, type ReactNode } from 'react';

type Box = { right: number; top: number; width: number; height: number };
const storageKey = 'orvd.page-chat.bounds';
const initial = (): Box => ({ right: 16, top: 72, width: 350, height: Math.min(580, innerHeight - 96) });

function restore() {
  try {
    const box: Box = JSON.parse(localStorage.getItem(storageKey) ?? 'null');
    if (box && [box.right, box.top, box.width, box.height].every(Number.isFinite)) return box;
  } catch { /* Storage is optional. */ }
  return initial();
}

function fit(box: Box, small: boolean): Box {
  const width = Math.min(innerWidth - 16, small ? 268 : Math.max(300, box.width));
  const height = Math.min(innerHeight - 16, small ? 46 : Math.max(300, box.height));
  return { width, height, right: Math.max(8, Math.min(box.right, innerWidth - width - 8)),
    top: Math.max(8, Math.min(box.top, innerHeight - height - 8)) };
}

export function FloatingChat({ collapsed: small, onToggle, heading, actions, children }: {
  collapsed: boolean; onToggle: () => void;
  heading: ReactNode; actions: ReactNode; children: ReactNode;
}) {
  const [box, setBox] = useState(restore);
  useEffect(() => {
    const resize = () => setBox(previous => ({ ...previous }));
    window.addEventListener('resize', resize);
    return () => window.removeEventListener('resize', resize);
  }, []);
  const bounds = fit(box, small);
  function place(next: Box) {
    setBox(next);
    try { localStorage.setItem(storageKey, JSON.stringify(next)); } catch { /* Optional. */ }
  }
  function drag(event: PointerEvent<HTMLElement>, resize = false) {
    if (event.button !== 0 || !event.isPrimary) return;
    event.preventDefault();
    const handle = event.currentTarget;
    handle.setPointerCapture(event.pointerId);
    let next = box;
    handle.onpointermove = e => {
      const dx = e.clientX - event.clientX, dy = e.clientY - event.clientY;
      if (resize) {
        next = fit({ ...bounds, width: Math.min(bounds.width - dx, innerWidth - bounds.right - 8),
          height: Math.min(bounds.height + dy, innerHeight - bounds.top - 8) }, false);
      } else {
        const { right, top } = fit({ ...box, right: bounds.right - dx, top: bounds.top + dy }, small);
        next = { ...box, right, top };
      }
      setBox(next);
    };
    handle.onlostpointercapture = () => {
      handle.onpointermove = handle.onlostpointercapture = null;
      place(next);
    };
  }
  const label = small ? '展开助手' : '收起助手';
  return <aside className={'modeling-chat page-chat' + (small ? ' compact' : '')} aria-label="网页助手" style={bounds}>
    <header className="chat-header">
      <div className="chat-handle" title="拖动窗口，双击复位" onPointerDown={e => drag(e)} onDoubleClick={() => place(initial())}>
        <svg width="22" height="22" viewBox="0 0 24 24" fill="none" aria-hidden="true">
          <path fill="currentColor" d="M10 3Q11 12 20 13Q11 14 10 23Q9 14 0 13Q9 12 10 3M19 0Q19.5 4.5 24 5Q19.5 5.5 19 10Q18.5 5.5 14 5Q18.5 4.5 19 0"/>
        </svg>
        {heading}
      </div>
      {actions}
      <button type="button" className="chat-toggle" aria-label={label} aria-expanded={!small} title={label}
        onClick={onToggle}>
        <svg width="16" height="16" viewBox="0 0 16 16" stroke="currentColor" strokeWidth="1.5" fill="none" aria-hidden="true">
          <path d={small ? 'M2 2h12v12H2z' : 'M2 9h12'}/>
        </svg>
      </button>
    </header>
    <div className="chat-body" hidden={small}>{children}</div>
    {!small && <div className="chat-grip" title="调整窗口大小" onPointerDown={e => drag(e, true)} />}
  </aside>;
}
