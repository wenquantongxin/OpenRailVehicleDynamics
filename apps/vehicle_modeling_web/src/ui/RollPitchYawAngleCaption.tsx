import type { AngleCaption } from './roll_pitch_yaw_angle_captions.ts';

export function RollPitchYawAngleCaption({ caption }: { caption: AngleCaption }) {
  return (
    <span className="angle-caption">
      <b className={`axis-letter axis-${caption.axis}`}>{caption.axis.toUpperCase()}</b>
      <span className="en">{caption.en}</span>
      <span className="zh">{caption.zh}</span>
    </span>
  );
}
