import type { ItemTitles } from '../service/vehicle_modeling_service_protocol.ts';
import { titleText } from './BilingualTitleText.tsx';
import { shownChoice } from './token_choice_select_rules.ts';

// The input of a token: a select of the choices the service names, taking a
// choice the moment it is made. A value that is none of the choices shows no
// choice; undefined is a creation form's field with no choice yet.

export function TokenChoiceSelect(props: {
  label: string;
  titles: ItemTitles;
  choices: readonly string[];
  value: string | null | undefined;
  disabled: boolean;
  refused: boolean;
  onChoose: (token: string) => void;
}) {
  return <ChoiceSelect {...props} options={props.choices.map((value) => ({ value, label: titleText(props.titles[value]!) }))} />;
}

export function ChoiceSelect(props: {
  label: string;
  options: readonly { label: string; value: string }[];
  value: string | null | undefined;
  disabled?: boolean;
  refused?: boolean;
  onChoose: (value: string) => void;
}) {
  const shown = shownChoice(props.value, props.options.map((option) => option.value));
  return (
    <select
      className={`token-select ${shown === undefined ? 'unchosen' : ''}`}
      aria-label={props.label}
      aria-invalid={props.refused}
      value={shown ?? ''}
      disabled={props.disabled}
      onChange={(event) => props.onChoose(event.target.value)}
    >
      {shown === undefined && (
        <option value="" disabled>
          Choose · 选择
        </option>
      )}
      {props.options.map(({ value, label }) => (
        <option key={value} value={value}>
          {label}
        </option>
      ))}
    </select>
  );
}
