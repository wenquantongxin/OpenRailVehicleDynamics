import { createContext, useContext, useId, useLayoutEffect, useRef, useState,
  type Dispatch, type HTMLAttributes, type ReactNode, type SetStateAction, type SyntheticEvent } from 'react';
import { createPortal } from 'react-dom';

const ActiveTooltip = createContext<[string | null, Dispatch<SetStateAction<string | null>>] | null>(null);

export function Tooltips({ children }: { children: ReactNode }) {
  const active = useState<string | null>(null);
  return <ActiveTooltip.Provider value={active}>{children}</ActiveTooltip.Provider>;
}

export function Tooltip({ text, shortcut, children }: {
  text: string;
  shortcut?: string;
  children: (trigger: HTMLAttributes<HTMLElement>) => ReactNode;
}) {
  const id = useId();
  const [active, setActive] = useContext(ActiveTooltip)!;
  const anchor = useRef<HTMLElement>(null);
  const bubble = useRef<HTMLSpanElement>(null);
  const open = active === id;
  const show = (event: SyntheticEvent<HTMLElement>) => {
    anchor.current = event.currentTarget;
    setActive(id);
  };
  const hide = () => setActive((current) => current === id ? null : current);

  useLayoutEffect(() => {
    if (!open) return;
    const tip = bubble.current!;
    const gap = 6;
    const place = () => {
      const rect = anchor.current!.getBoundingClientRect();
      const below = rect.bottom + gap;
      const left = rect.left + (rect.width - tip.offsetWidth) / 2;
      tip.style.left = Math.max(gap, Math.min(left, document.documentElement.clientWidth - tip.offsetWidth - gap)) + 'px';
      tip.style.top = (below + tip.offsetHeight + gap <= window.innerHeight ? below : Math.max(gap, rect.top - gap - tip.offsetHeight)) + 'px';
    };
    const escape = (event: KeyboardEvent) => { if (event.key === 'Escape') setActive(null); };
    place();
    window.addEventListener('resize', place);
    window.addEventListener('scroll', place, true);
    window.addEventListener('keydown', escape);
    return () => {
      window.removeEventListener('resize', place);
      window.removeEventListener('scroll', place, true);
      window.removeEventListener('keydown', escape);
    };
  }, [open, text, shortcut, setActive]);

  return <>{children({
    'aria-describedby': open ? id : undefined,
    onPointerEnter: show, onPointerLeave: hide, onPointerDown: hide, onBlur: hide,
    onFocus: (event) => { if (event.currentTarget.matches(':focus-visible')) show(event); },
  })}
    {open && createPortal(<span className="tool-tip" role="tooltip" id={id} ref={bubble}>
      {text}{shortcut && <> <kbd>{shortcut}</kbd></>}
    </span>, document.body)}
  </>;
}
