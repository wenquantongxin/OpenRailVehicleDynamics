import { useRef, useState } from 'react';
import { createPortal } from 'react-dom';

import { CenteredModalDialog } from './CenteredModalDialog.tsx';

function ColorSample({ color }: { color: string }) {
  return <span className="rgb-sample">
    <span aria-hidden="true" style={{ backgroundColor: color }} />{color}
  </span>;
}

export function RgbColorButton({ color, custom, disabled, onChoose }: {
  color: string | null;
  custom: boolean;
  disabled?: boolean;
  onChoose: (color: string) => void;
}) {
  const [open, setOpen] = useState(false);
  const button = useRef<HTMLButtonElement>(null);
  function close() {
    setOpen(false);
    requestAnimationFrame(() => button.current?.focus({ preventScroll: true }));
  }
  return <div className="rgb-choice">
    <button type="button" className="chip" ref={button} aria-haspopup="dialog"
      disabled={disabled} onClick={() => setOpen(true)}>RGB…</button>
    {custom && color && <><span aria-hidden="true">✓</span><ColorSample color={color} /></>}
    {open && createPortal(<RgbColorDialog color={color} onCancel={close} onApply={next => {
      close();
      if (!disabled && next !== color) onChoose(next);
    }} />, document.body)}
  </div>;
}

const channels = ['R', 'G', 'B'];

function validChannel(text: string) {
  return /^\d+$/.test(text) && Number(text) <= 255;
}

function RgbColorDialog({ color, onCancel, onApply }: {
  color: string | null;
  onCancel: () => void;
  onApply: (color: string) => void;
}) {
  const [values, setValues] = useState(() => channels.map((_, index) =>
    color === null ? '' : String(parseInt(color.slice(1 + 2 * index, 3 + 2 * index), 16))));
  const rgb = values.every(validChannel)
    ? '#' + values.map(text => Number(text).toString(16).padStart(2, '0')).join('').toUpperCase()
    : null;

  return <CenteredModalDialog en="RGB color" zh="RGB 颜色" className="rgb-dialog" onDismiss={onCancel}>
    <form className="dialog-body" onSubmit={event => {
      event.preventDefault();
      // A submit in this portal must not submit the element creation form.
      event.stopPropagation();
      if (rgb !== null) onApply(rgb);
    }}>
      <p className="dialog-note">
        Enter an integer from 0 to 255 for each channel.
        <span className="zh">每项填写 0 至 255 的整数。</span>
      </p>
      <div className="number-fields count-3">
        {values.map((text, i) => (
          <label key={channels[i]} className="dialog-field">
            {channels[i]}
            <input type="text" inputMode="numeric" value={text} autoFocus={i === 0}
              aria-invalid={text !== '' && !validChannel(text)}
              onChange={event => setValues(values.map((value, j) => i === j ? event.target.value : value))} />
          </label>
        ))}
      </div>
      <div className="form-buttons">
        {rgb && <ColorSample color={rgb} />}
        <button type="submit" className="chip primary" disabled={rgb === null}>Apply <span className="zh">应用</span></button>
        <button type="button" className="chip" onClick={onCancel}>Cancel <span className="zh">取消</span></button>
      </div>
    </form>
  </CenteredModalDialog>;
}
