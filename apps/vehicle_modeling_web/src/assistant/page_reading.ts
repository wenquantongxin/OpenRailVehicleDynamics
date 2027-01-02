// Keep the actual elements in the browser. A number is an address in one
// observation, never an index to look up in a later, possibly reordered DOM.
export const assistantSelector = '[data-assistant-window]';
const controls = 'button, input:not([type=hidden]), select, textarea, summary, a[href], [role=option], [role=button]';
const words = (value?: string | null) => value?.replace(/\s+/g, ' ').trim() ?? '';

// A <wbr> is a wrapping opportunity inside a name, not a separator.
function* contents(el: Element) {
  let run = '';
  for (const child of el.childNodes) {
    if (child instanceof Text) run += child.data;
    else if (child instanceof Element && child.tagName !== 'WBR') {
      if (run) yield run;
      run = '';
      yield child;
    }
  }
  if (run) yield run;
}

function text(el?: Element | null): string {
  if (!el) return '';
  if (el instanceof HTMLOptionElement) return el.text;
  return words(Array.from(contents(el), child => typeof child === 'string' ? child :
    child.getAttribute('aria-hidden') === 'true' ? '' : text(child)).join(' '));
}

export function modal() {
  return Array.from(document.querySelectorAll<HTMLDialogElement>('dialog:modal')).at(-1);
}

export function pageTitle() {
  const main = document.querySelector('main[aria-label]');
  if (!main) return document.querySelector<HTMLElement>('[data-page-title]')?.dataset.pageTitle ?? '';
  const name = main.getAttribute('aria-label')!;
  const label = text(main.querySelector('h2'));
  return label.startsWith(name) ? name : [name, label].filter(Boolean).join(' · ');
}

function label(el: HTMLElement): string {
  const referenced = el.getAttribute('aria-labelledby')?.split(' ').map(id => text(document.getElementById(id))).join(' ');
  const field = el instanceof HTMLSelectElement || el instanceof HTMLInputElement || el instanceof HTMLTextAreaElement;
  const caption = el.getAttribute('aria-label') || referenced ||
    (field ? text(el.labels?.[0]) || el.getAttribute('placeholder') : text(el)) || el.title || '(unnamed · 未标名称)';
  return [caption, el.getAttribute('aria-description')].filter(Boolean).join(' · ');
}

function shown(el: HTMLElement) {
  return !el.closest('[inert],[hidden],[aria-hidden=true]') &&
    getComputedStyle(el).visibility === 'visible' && el.getClientRects().length > 0;
}

function disabled(el: HTMLElement) {
  return el.matches(':disabled,[aria-disabled=true]');
}

export function valueOf(el: HTMLElement) {
  if (el instanceof HTMLInputElement && ['checkbox', 'radio'].includes(el.type)) return 'checked=' + el.checked;
  if (el instanceof HTMLSelectElement) return text(el.selectedOptions[0]);
  if (el instanceof HTMLInputElement || el instanceof HTMLTextAreaElement) return JSON.stringify(el.value);
  const expanded = el.tagName === 'SUMMARY' && el.parentElement instanceof HTMLDetailsElement
    ? String(el.parentElement.open) : el.getAttribute('aria-expanded');
  return [expanded && 'expanded=' + expanded, ...['current', 'pressed', 'selected', 'checked', 'busy'].map(key =>
    el.hasAttribute('aria-' + key) && key + '=' + el.getAttribute('aria-' + key))].filter(Boolean).join(' ');
}

function context(el: HTMLElement) {
  const row = el.closest('tr');
  const tree = el.closest<HTMLElement>('[data-row]');
  const subject = el.closest('aside') && document.querySelector('[data-subject] [aria-current=true]')?.closest<HTMLElement>('[data-subject]');
  return [tree?.dataset.row, subject?.dataset.subject, el.closest<HTMLElement>('[data-property]')?.dataset.property,
    el.closest<HTMLElement>('[data-table]')?.dataset.table, el.closest<HTMLElement>('[data-object]')?.dataset.object,
    text(row?.querySelector('th')), text(row?.querySelector('time')), label(el)].filter(Boolean).join(' / ');
}

type Target = { el: HTMLElement; context: string; value: string };
export type Reading = { surface: HTMLElement; title: string; page: string; targets: Map<number, Target> };
let nextNumber = 1;

export function readPage(): Reading {
  const surface = modal() ?? document.body;
  const title = pageTitle();
  const targets = new Map<number, Target>();
  const lines = [title];
  const selected = document.querySelector<HTMLElement>('[data-subject] [aria-current=true]');
  if (surface !== document.body) lines.push('Dialog · ' + surface.getAttribute('aria-label'));
  else if (selected && shown(selected)) lines.push('Selected · ' + selected.closest<HTMLElement>('[data-subject]')!.dataset.subject);

  function walk(el: HTMLElement) {
    if (el.matches('script, style, template, [hidden], [inert], [aria-hidden=true], ' + assistantSelector)) return;
    const style = getComputedStyle(el);
    if (style.display === 'none' || style.visibility !== 'visible') return;
    if (el.matches('canvas')) {
      lines.push(`[visual] ${el.ariaLabel ?? '3D'}`);
      return;
    }
    if (el.matches(controls)) {
      if (!shown(el)) return;
      const id = nextNumber++;
      const value = valueOf(el);
      const role = el.getAttribute('role') || (el instanceof HTMLInputElement ? el.type : el.localName);
      const options = el instanceof HTMLSelectElement ? 'options=' + JSON.stringify(Array.from(el.options, o => text(o))) : '';
      const state = [disabled(el) && 'disabled', el.hasAttribute('readonly') && 'readonly',
        el.getAttribute('aria-invalid') === 'true' && 'invalid', document.activeElement === el && 'focused'];
      lines.push([`[${id}]`, role, label(el), value, ...state, options].filter(Boolean).join(' '));
      targets.set(id, { el, context: context(el), value });
      return;
    }
    if (el.dataset.property) lines.push('property ' + el.dataset.property);
    if (el.tagName === 'TR') lines.push('—');
    if (el.matches('section, nav, main, [role=group], [role=alert], output') && el.ariaLabel) lines.push(el.ariaLabel);
    for (const child of contents(el)) {
      if (typeof child === 'string') {
        const value = words(child);
        if (value) lines.push(value);
      } else {
        if (el instanceof HTMLDetailsElement && !el.open && child.tagName !== 'SUMMARY') continue;
        if (child instanceof HTMLElement) walk(child);
        else if (child.ariaLabel) lines.push('[visual] ' + child.ariaLabel);
      }
    }
  }
  walk(surface);
  const raw = lines.join('\n');
  const limit = 48000;
  const page = raw.length > limit ? raw.slice(0, limit) + `\n[Truncated · 已截断 ${limit}/${raw.length}]` : raw;
  return { surface, title, page, targets };
}

export function currentTarget(reading: Reading, id: number) {
  const target = reading.targets.get(id);
  if (!target || reading.surface !== (modal() ?? document.body) || reading.title !== pageTitle() ||
    !reading.surface.contains(target.el) || !shown(target.el) || target.context !== context(target.el) ||
    target.value !== valueOf(target.el)) throw new Error('Target changed · 页面或目标已变化，需要重新读页');
  if (disabled(target.el)) throw new Error('Disabled · 目标控件已禁用');
  return target.el;
}

export function readBack(el: HTMLElement) {
  return el.isConnected && shown(el) ? [label(el), valueOf(el)].filter(Boolean).join(' ') : 'No longer shown · 原控件已离开页面';
}
