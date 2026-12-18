import type { BilingualTitle } from '../service/vehicle_modeling_service_protocol.ts';
import { ToolbarIcon } from './ToolbarIcon.tsx';
import { Tooltip } from './Tooltip.tsx';

/** A mark that shows a note while the pointer or the keyboard is on it. */
export function NoteMark({ note }: { note: BilingualTitle }) {
  const text = `${note.en}\n${note.zh}`;
  return <Tooltip text={text}>{(trigger) =>
    <button type="button" {...trigger} className="note-mark" aria-label={text}><ToolbarIcon name="info" /></button>}
  </Tooltip>;
}
