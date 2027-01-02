import type { KeyboardEvent } from 'react';

import { angleInputLabel, rollPitchYawCaptions } from './roll_pitch_yaw_angle_captions.ts';
import { RollPitchYawAngleCaption } from './RollPitchYawAngleCaption.tsx';

export function RollPitchYawAngleInputs(props: {
  texts: readonly string[];
  /** Whether each input's text differs from the angle shown. */
  changed: readonly boolean[];
  unreadableAt: number | null;
  refused: boolean;
  readOnly: boolean;
  onText: (position: number, text: string) => void;
  onKeyDown?: (event: KeyboardEvent<HTMLInputElement>) => void;
}) {
  return (
    <>
      <p className="angle-order-note">
        Fixed axes X → Y → Z <span className="zh">绕固定轴依次旋转</span>
      </p>
      {rollPitchYawCaptions.map((caption, position) => (
        <label className="angle-field" key={caption.axis}>
          <RollPitchYawAngleCaption caption={caption} />
          <input
            type="text"
            inputMode="decimal"
            spellCheck={false}
            autoComplete="off"
            aria-label={angleInputLabel(caption)}
            aria-description="Angle (rad) · 角度 (rad)"
            aria-invalid={props.unreadableAt === position || props.refused}
            className={props.changed[position] ? 'changed' : ''}
            readOnly={props.readOnly}
            value={props.texts[position]}
            onChange={(event) => props.onText(position, event.target.value)}
            onKeyDown={props.onKeyDown}
          />
        </label>
      ))}
    </>
  );
}
