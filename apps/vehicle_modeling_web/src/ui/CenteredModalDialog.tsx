import { useLayoutEffect, useRef, type ReactNode } from 'react';

import { DockedPanelTitleStrip } from './DockedPanelTitleStrip.tsx';

export function CenteredModalDialog(props: { en: string; zh: string; className: string; onDismiss: () => void; children: ReactNode }) {
  const dialog = useRef<HTMLDialogElement>(null);
  useLayoutEffect(() => {
    const shown = dialog.current!;
    // A document-modal dialog would disable the separate assistant as well.
    const local = shown.parentElement?.classList.contains('workspace-shade');
    const previous = document.activeElement;
    if (local) shown.show();
    else shown.showModal();
    return () => {
      const restore = local && shown.contains(document.activeElement);
      shown.close();
      if (restore && previous instanceof HTMLElement) queueMicrotask(() => {
        if (document.activeElement === document.body) previous.focus({ preventScroll: true });
      });
    };
  }, []);
  return (
    <dialog
      ref={dialog}
      className={`modal-dialog ${props.className}`}
      aria-label={props.en}
      onKeyDown={event => {
        if (event.key === 'Escape' && !event.defaultPrevented && !event.nativeEvent.isComposing && !event.currentTarget.matches(':modal')) {
          event.preventDefault();
          props.onDismiss();
        }
      }}
      onCancel={(event) => {
        event.preventDefault();
        props.onDismiss();
      }}
    >
      <DockedPanelTitleStrip en={props.en} zh={props.zh} />
      {props.children}
    </dialog>
  );
}
