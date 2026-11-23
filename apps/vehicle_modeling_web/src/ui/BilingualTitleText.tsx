import type { BilingualTitle } from '../service/vehicle_modeling_service_protocol.ts';

export function titleText(title: BilingualTitle): string {
  return `${title.en} ${title.zh}`;
}

export function BilingualTitleText({ title }: { title: BilingualTitle }) {
  return (
    <>
      <span className="en">{title.en}</span> <span className="zh">{title.zh}</span>
    </>
  );
}
