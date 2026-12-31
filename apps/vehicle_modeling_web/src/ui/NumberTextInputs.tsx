import { onDevice } from '../service/modeling_transport.ts';
import type { KeyboardEvent } from 'react';

import type { BilingualTitle } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';

/** The input of a number, or the three of a vector, as texts. */
export function NumberTextInputs(props: {
  label: string;
  componentTitles?: readonly BilingualTitle[] | undefined;
  texts: readonly string[];
  /** Whether each input's text differs from the value shown. */
  changed: readonly boolean[];
  unreadableAt: number | null;
  refused: boolean;
  readOnly: boolean;
  onText: (position: number, text: string) => void;
  onKeyDown?: (event: KeyboardEvent<HTMLInputElement>) => void;
}) {
  const { label } = props;
  return (
    <>
      {props.texts.map((text, position) => {
        const title = props.componentTitles?.[position];
        const component = title ? titleText(title) : `[${position}]`;
        const input = (
          <input
            key={position}
            type="text"
            inputMode={onDevice ? 'text' : 'decimal'}
            autoCapitalize="none" autoCorrect="off" enterKeyHint="done"
            spellCheck={false}
            autoComplete="off"
            aria-label={props.texts.length === 1 ? label : `${label} ${component}`}
            aria-invalid={props.unreadableAt === position || props.refused}
            className={props.changed[position] ? 'changed' : ''}
            readOnly={props.readOnly}
            value={text}
            onChange={(event) => props.onText(position, event.target.value)}
            onKeyDown={props.onKeyDown}
          />
        );
        if (!title) return input;
        return (
          <label className="coordinate-field" key={position}>
            <span><BilingualTitleText title={title} /></span>
            {input}
          </label>
        );
      })}
    </>
  );
}
