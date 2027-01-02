import type { Action, Step } from './assistant_protocol.ts';
import { assistantSelector, currentTarget, readBack, readPage, valueOf, type Reading } from './page_reading.ts';

// Observe only when the UI is waiting for its own requests. Values and
// refusals are always read from the page, never from the service protocol.
export class PageActivity {
  pending = 0;
  gestures = new Set<number>();

  track<T>(work: Promise<T>) {
    this.pending++;
    const done = () => { this.pending--; };
    void work.then(done, done);
    return work;
  }

  async settled(signal: AbortSignal) {
    const start = performance.now();
    let frames = 0;
    while (frames < 2) {
      signal.throwIfAborted();
      await new Promise<void>((resolve, reject) => {
        const aborted = () => { cancelAnimationFrame(frame); reject(signal.reason); };
        const frame = requestAnimationFrame(() => { signal.removeEventListener('abort', aborted); resolve(); });
        signal.addEventListener('abort', aborted, { once: true });
      });
      frames = this.pending || this.gestures.size || document.hidden ? 0 : frames + 1;
      if (this.pending && performance.now() - start > 30000) throw new Error('Page still busy · 页面还在等待响应');
    }
  }
}

function fill(el: HTMLElement, value: string) {
  if (!(el instanceof HTMLInputElement || el instanceof HTMLTextAreaElement) || el.readOnly ||
    el.matches('[type=file],[type=radio],[type=checkbox]')) throw new Error('Not a text field · 该控件不能填入文字');
  // Use the native setter so React observes the same change as for typing.
  const proto = el instanceof HTMLInputElement ? HTMLInputElement.prototype : HTMLTextAreaElement.prototype;
  Object.getOwnPropertyDescriptor(proto, 'value')!.set!.call(el, value);
  el.dispatchEvent(new Event('input', { bubbles: true }));
  el.dispatchEvent(new Event('change', { bubbles: true }));
}

function press(el: HTMLElement, key: string) {
  if (!['Enter', 'Escape', 'Tab', 'ArrowDown', 'ArrowUp'].includes(key)) throw new Error('Unknown key · 未识别的按键');
  const apply = el.dispatchEvent(new KeyboardEvent('keydown', { key, bubbles: true, cancelable: true }));
  if (apply) {
    if (key === 'Tab') el.blur();
    if (key === 'Enter' && el instanceof HTMLInputElement) el.form?.requestSubmit();
    if (key === 'Enter' && el instanceof HTMLButtonElement) el.click();
    if (key === 'Escape') el.closest('dialog')?.dispatchEvent(new Event('cancel', { cancelable: true }));
  }
  el.dispatchEvent(new KeyboardEvent('keyup', { key, bubbles: true }));
}

function perform(el: HTMLElement, action: Action) {
  switch (action.op) {
    case 'click':
      if (el.matches('input[type=file]')) throw new Error('Choose the file in the browser · 请手动选择本地文件');
      el.click();
      break;
    case 'fill': fill(el, action.value); break;
    case 'select': {
      if (!(el instanceof HTMLSelectElement)) throw new Error('Expected a select · 需要下拉框');
      const choices = Array.from(el.options).filter(o => !o.disabled && o.text === action.value);
      if (choices.length !== 1) throw new Error('Option missing or ambiguous · 选项不存在或重名');
      el.value = choices[0]!.value;
      el.dispatchEvent(new Event('change', { bubbles: true }));
      break;
    }
    case 'press': press(el, action.value); break;
    case 'hover': el.dispatchEvent(new PointerEvent('pointerover', { bubbles: true, pointerType: 'mouse' })); break;
  }
}

function refusals() {
  const visible = (selector: string) => Array.from(document.querySelectorAll<HTMLElement>(selector))
    .filter(el => !el.closest(assistantSelector) && el.getClientRects().length);
  const messages = visible('[role=alert]').map(el => el.innerText);
  // A draft edit can be accepted and still fail the mechanical check.
  const failed = document.querySelector<HTMLElement>('[data-check-status=failed], [data-check-status=stopped]');
  if (failed) messages.push('Draft status · 草稿状态 ' + failed.innerText);
  return { messages, invalid: new Set(visible('[aria-invalid=true]')) };
}

function refusalSince(before: ReturnType<typeof refusals>, submitted?: HTMLFormElement) {
  const after = refusals();
  const message = after.messages.find(reason => !before.messages.includes(reason));
  if (message) return message;
  // A form may leave its old marks in place while the user corrects it.
  // On submission check every marked field again, even on a repeated refusal.
  for (const field of after.invalid) {
    if (!before.invalid.has(field) || submitted?.contains(field)) return 'Invalid · 请检查 ' + readBack(field);
  }
}

export async function performActions(reading: Reading, actions: Action[], activity: PageActivity,
  signal: AbortSignal, onStep: (caption: string, el?: HTMLElement) => void) {
  const steps: Step[] = [];
  let halted = false;
  for (const action of actions) {
    const target = reading.targets.get(action.target);
    const start = performance.now();
    const step: Step = { action, target: target?.context ?? '', status: 'skipped', detail: '', ms: 0 };
    steps.push(step);
    if (halted || signal.aborted) continue;
    let dispatched = false;
    try {
      await activity.settled(signal);
      if (action.op === 'read') {
        step.status = 'done';
        step.detail = 'Page read · 已读取页面';
      } else {
        const el = currentTarget(reading, action.target);
        el.scrollIntoView({ block: 'nearest', inline: 'nearest' });
        onStep(step.target, el);
        const before = readBack(el);
        const old = refusals();
        if (action.op !== 'hover' && !el.matches('[role=option]') && document.activeElement !== el) {
          // Leaving the preceding field can itself submit an edit.
          el.focus({ preventScroll: true });
          await activity.settled(signal);
          const refusal = refusalSince(old);
          if (refusal) throw new Error('On leaving the previous field · 上一项失焦后 ' + refusal);
          if (el.getAttribute('role') !== 'combobox') currentTarget(reading, action.target);
        }
        const form = el.closest('form');
        let submitted: HTMLFormElement | undefined;
        const noteSubmission = () => { submitted = form!; };
        form?.addEventListener('submit', noteSubmission, true);
        try { perform(el, action); }
        finally { form?.removeEventListener('submit', noteSubmission, true); }
        dispatched = true;
        await activity.settled(signal);
        const after = readBack(el);
        const error = refusalSince(old, submitted);
        const mismatch = (action.op === 'fill' && (el instanceof HTMLInputElement || el instanceof HTMLTextAreaElement)
          && el.value !== action.value) || (action.op === 'select' && el instanceof HTMLSelectElement &&
          el.selectedOptions[0]?.text !== action.value);
        step.detail = [before + ' → ' + after, error, mismatch && 'Value differs · 读回不符'].filter(Boolean).join('\n');
        step.status = error || mismatch ? 'failed' : 'done';
        // Later actions may address the same field (fill, then Enter).
        if (target) target.value = valueOf(el);
      }
    } catch (error) {
      step.status = dispatched ? 'unknown' : signal.aborted ? 'skipped' : 'failed';
      step.detail = signal.aborted ? 'Interrupted · 操作中断' : (error as Error).message;
    }
    step.ms = Math.round(performance.now() - start);
    halted = step.status !== 'done';
  }
  return { steps, reading: readPage() };
}
