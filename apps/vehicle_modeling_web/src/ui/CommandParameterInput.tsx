import { useState, type FormEvent } from 'react';

import type { ChoiceDescription } from '../service/vehicle_modeling_service_protocol.ts';
import { BilingualTitleText, titleText } from './BilingualTitleText.tsx';
import { ChoiceSelect } from './TokenChoiceSelect.tsx';

export function CommandParameterInput(props: {
  choice: ChoiceDescription;
  value: string | undefined;
  onChoose: (value: string) => void;
}) {
  return (
    <label className="command-parameter">
      <span><BilingualTitleText title={props.choice.title} /></span>
      <ChoiceSelect label={titleText(props.choice.title)} options={props.choice.options} value={props.value} onChoose={props.onChoose} />
    </label>
  );
}

export function ChoiceActionForm(props: {
  choice: ChoiceDescription;
  onConfirm: (value: string) => void;
}) {
  const [value, setValue] = useState<string>();
  function confirm(event: FormEvent) {
    event.preventDefault();
    if (value === undefined) return;
    props.onConfirm(value);
    setValue(undefined);
  }
  return (
    <form className="choice-action" onSubmit={confirm}>
      <CommandParameterInput choice={props.choice} value={value} onChoose={setValue} />
      <button type="submit" className="chip" disabled={value === undefined}>Apply 应用</button>
    </form>
  );
}
