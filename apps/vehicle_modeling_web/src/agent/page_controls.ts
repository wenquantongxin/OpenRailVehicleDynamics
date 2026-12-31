// Work only with rendered controls. The chat is outside .app and never gets an id.
type Action = { op: 'click' | 'fill' | 'select' | 'press' | 'wait'; id?: number; value?: string };
const delay = (ms: number) => new Promise(resolve => setTimeout(resolve, ms));
const text = (el: Element | null) => (el?.textContent ?? '').replace(/\s+/g, ' ').trim();
const visible = (el: HTMLElement) => el.getClientRects().length > 0 && !el.closest('[hidden], [inert], [aria-hidden="true"]') &&
  getComputedStyle(el).visibility === 'visible';
const disabled = (el: HTMLElement) => el.matches(':disabled, [readonly], [aria-disabled="true"], .danger');
const omit = '.project-file-form, .projects-folder, details, .remove-button, input[type=file], input[type=password], .project-choices';
const controls = 'button, input, select, [role=option]';
const notes = 'h1, h2, h3, .edited-name, .selection-title, .attachment-summary, .form-note, .property.read-only, ' +
  '.job-progress, [role=status], [role=alert], .view-notice, .result-prompt, output, [role=img][aria-label], .removal-question';

function label(el: HTMLElement) {
  const title = el.getAttribute('aria-label') || text(el.closest('label')?.querySelector('span') ?? null)
    || text(el) || el.getAttribute('placeholder') || el.tagName;
  return title.replace(/\s+/g, ' ').slice(0, 150);
}

function surface() {
  const app = document.querySelector<HTMLElement>('#root .app')!;
  return app.querySelector<HTMLElement>('dialog[open], .open-card') ?? app;
}

function viewport(root: HTMLElement) {
  const canvas = Array.from(root.querySelectorAll('canvas')).find(visible);
  if (!canvas) return;
  canvas.dispatchEvent(new Event('capture-viewport'));
  const copy = document.createElement('canvas');
  const ratio = Math.min(1, 720 / Math.max(canvas.width, canvas.height));
  copy.width = Math.round(canvas.width * ratio);
  copy.height = Math.round(canvas.height * ratio);
  copy.getContext('2d')!.drawImage(canvas, 0, 0, copy.width, copy.height);
  return copy.toDataURL('image/jpeg', 0.82).split(',')[1];
}

export class PageControls {
  private ids = new WeakMap<HTMLElement, number>();
  private next = 1;
  private targets = new Map<number, { el: HTMLElement; title: string }>();

  read(image = false) {
    const root = surface();
    const lines: string[] = [];
    const targets = new Map<number, { el: HTMLElement; title: string }>();
    let previousRow: Element | null = null;
    for (const el of root.querySelectorAll<HTMLElement>(controls + ', ' + notes)) {
      if (!visible(el) || el.closest(omit)) continue;
      if (!el.matches(controls)) {
        if (el.closest('button')) continue;
        lines.push((el.getAttribute('aria-label') ?? '') + ' ' + text(el).slice(0, 260));
        continue;
      }
      const row = el.closest('.tree-row');
      if (row && row !== previousRow) {
        const parent = row.parentElement?.parentElement?.closest('.tree-branch');
        const owner = text(parent?.querySelector(':scope > .tree-row .row-label') ?? null);
        lines.push('• ' + (owner ? owner + ' / ' : '') + text(row.querySelector('.row-label')));
      }
      previousRow = row;
      const title = label(el);
      let id = this.ids.get(el);
      if (!id) { id = this.next++; this.ids.set(el, id); }
      if (!disabled(el)) targets.set(id, { el, title });
      let line = (disabled(el) ? '(disabled)' : '[' + id + ']') + ' ' + title;
      if (el instanceof HTMLInputElement) {
        line += el.type === 'checkbox' || el.type === 'radio' ? ' checked=' + el.checked
          : ' ' + (el.getAttribute('role') ?? 'input') + '=' + JSON.stringify(el.value.slice(0, 120));
      } else if (el instanceof HTMLSelectElement) {
        line += ' select=' + text(el.selectedOptions[0] ?? null) + ' options=' +
          Array.from(el.options).slice(0, 30).map(o => text(o)).join('|');
      }
      for (const key of ['expanded','current','checked','pressed','invalid']) {
        if (el.getAttribute('aria-' + key) === 'true') line += ' ' + key;
      }
      if (row) lines[lines.length - 1] += ' ' + (el.matches('.row-label') ? line.replace(title, 'label') : line);
      else lines.push(line);
    }
    this.targets = targets;
    const page = lines.join('\n').replace(/\/(?:Users|private|var|home|tmp)\/[^\s"]+/g, '[local]').slice(0, 14000);
    return { page, ...(image && { jpeg: viewport(root) }) };
  }

  async operate(actions: Action[], signal: AbortSignal) {
    const done: string[] = [];
    for (const { op, id, value } of actions) {
      signal.throwIfAborted();
      if (op === 'wait') { await delay(800); continue; }
      const target = id && this.targets.get(id);
      if (!target || !surface().contains(target.el) || !visible(target.el) || disabled(target.el) || label(target.el) !== target.title) {
        throw Error('[' + id + '] 已失效或不可用，请检查最新界面。');
      }
      const { el, title } = target;
      el.scrollIntoView({ block: 'nearest' });
      if (op === 'click') {
        if (el instanceof HTMLInputElement) el.focus();
        el.click();
      } else if (op === 'select' && el instanceof HTMLSelectElement) {
        const option = Array.from(el.options).find(o => text(o) === value && !o.disabled);
        if (!option) throw Error('未找到选项。');
        el.value = option.value;
        el.dispatchEvent(new Event('change', { bubbles: true }));
      } else if (op === 'select' && el.getAttribute('role') === 'combobox' && value) {
        el.focus();
        el.click();
        await delay(25);
        signal.throwIfAborted();
        const options = el.closest('.reference-picker')?.querySelectorAll<HTMLElement>('[role=option]');
        const match = Array.from(options ?? []).filter(o => visible(o) &&
          (text(o) === value || text(o.querySelector('.choice-name')) === value));
        if (match.length !== 1) throw Error('请从展开的下拉框中选择一个确切的选项。');
        match[0]!.click();
        el.blur();
      } else if (el instanceof HTMLInputElement && op === 'fill' && value !== undefined && el.getAttribute('role') !== 'combobox') {
        el.focus();
        // Dispatch the same input and blur events that commit a controlled React field.
        Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value')!.set!.call(el, value);
        el.dispatchEvent(new Event('input', { bubbles: true }));
        el.blur();
      } else if (el instanceof HTMLInputElement && op === 'press' && (value === 'Enter' || value === 'Escape')) {
        el.focus();
        el.dispatchEvent(new KeyboardEvent('keydown', { key: value, bubbles: true, cancelable: true }));
      } else throw Error('请核对控件类型与操作。');
      const row = el.closest('.tree-row');
      const name = row && !el.matches('.row-label') ? text(row.querySelector('.row-label')) + ' · ' + title : title;
      done.push(name + (value === undefined ? '' : ' → ' + value));
      await delay(85);
      if (Array.from(surface().querySelectorAll<HTMLElement>('[role=alert]')).some(visible)) break;
    }
    return done;
  }
}
