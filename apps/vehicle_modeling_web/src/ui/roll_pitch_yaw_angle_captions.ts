export interface AngleCaption {
  axis: 'x' | 'y' | 'z';
  en: string;
  zh: string;
}

export const rollPitchYawCaptions: readonly AngleCaption[] = [
  { axis: 'x', en: 'Roll', zh: '滚转' },
  { axis: 'y', en: 'Pitch', zh: '俯仰' },
  { axis: 'z', en: 'Yaw', zh: '偏航' },
];

export function angleInputLabel(caption: AngleCaption): string {
  return `${caption.en} ${caption.zh} (${caption.axis.toUpperCase()})`;
}
