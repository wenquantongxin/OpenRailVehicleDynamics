import type { ComponentPropsWithRef } from 'react';
import type { BilingualTitle } from '../service/vehicle_modeling_service_protocol.ts';
import { titleText } from './BilingualTitleText.tsx';
import { ToolbarIcon, type ToolbarIconName } from './ToolbarIcon.tsx';
import { Tooltip } from './Tooltip.tsx';

type Props = BilingualTitle & Omit<ComponentPropsWithRef<'button'>, 'type' | 'title'> & {
  icon: ToolbarIconName;
  shortcuts?: string[];
};

export function IconButton({ icon, en, zh, shortcuts, disabled, onClick, className = '', children, ...button }: Props) {
  const name = titleText({ en, zh });
  // Keep unavailable commands in the tab order so their explanations are reachable.
  return <Tooltip text={name} shortcut={shortcuts?.map((keys) => keys.replace('Control+', 'Ctrl+')).join(' · ')}>{(trigger) =>
    <button type="button" {...button} {...trigger} className={`icon-button ${className}`}
      aria-disabled={disabled || undefined} onClick={disabled ? undefined : onClick}
      aria-keyshortcuts={shortcuts?.join(' ')}>
      <ToolbarIcon name={icon} /><span className="visually-hidden">{name}</span>{children}
    </button>}
  </Tooltip>;
}
