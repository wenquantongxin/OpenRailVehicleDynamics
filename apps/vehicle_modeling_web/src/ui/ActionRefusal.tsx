import type { SessionState } from '../session/vehicle_editing_session.ts';

/** The service's reason next to the control that issued the command. */
export function ActionRefusal({ refusal, source }: { refusal: SessionState['commandRefusal']; source: string }) {
  return refusal?.source === source && <span className="action-refusal" role="alert">
    {refusal.message}
    {refusal.messageZh && <span className="reason-zh" lang="zh">{refusal.messageZh}</span>}
  </span>;
}
