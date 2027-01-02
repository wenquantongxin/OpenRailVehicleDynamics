import { useId } from 'react';
import type { TokenChoices } from '../service/vehicle_modeling_service_protocol.ts';
import { titleText } from './BilingualTitleText.tsx';
import { RgbColorButton } from './RgbColorDialog.tsx';
import { shownChoice } from './token_choice_select_rules.ts';
import { Tooltip } from './Tooltip.tsx';

interface ChoiceSelectProps {
  label: string;
  options: readonly { label: string; value: string }[];
  value: string | null | undefined;
  disabled?: boolean;
  refused?: boolean;
  onChoose: (value: string) => void;
}

export function TokenChoiceSelect({ description, ...props }: Omit<ChoiceSelectProps, 'options'> & { description: TokenChoices }) {
  const Control = description.colorSwatches ? ColorSwatches : ChoiceSelect;
  return <Control {...props} options={description.choices.map((value) => ({ value, label: titleText(description.choiceTitles[value]!) }))} />;
}

function ColorSwatches({ label, options, value, disabled, refused, onChoose }: ChoiceSelectProps) {
  const group = useId();
  const followStyle = 'follow_style';
  const selected = value ?? followStyle;
  return <>
    <div className="color-swatches" role="radiogroup" aria-label={label} aria-invalid={refused}>
      {options.map((option) => {
        const follows = option.value === followStyle;
        return <Tooltip key={option.value} text={option.label}>{(trigger) => (
          <label className={follows ? 'follow-style' : undefined}>
            <input {...trigger} type="radio" name={group} aria-label={option.label} value={option.value}
              checked={selected === option.value} aria-disabled={disabled || undefined}
              onClick={disabled ? event => event.preventDefault() : undefined}
              onChange={() => { if (!disabled) onChoose(option.value); }} />
            <span aria-hidden="true" style={follows ? undefined : { backgroundColor: option.value }}>{follows && option.label}</span>
          </label>
        )}</Tooltip>;
      })}
    </div>
    <RgbColorButton color={selected === followStyle ? null : selected}
      custom={!options.some(option => option.value === selected)} disabled={disabled} onChoose={onChoose} />
  </>;
}

export function ChoiceSelect(props: ChoiceSelectProps) {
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
