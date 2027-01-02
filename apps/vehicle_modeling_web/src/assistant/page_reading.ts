import { addRow, present, type Parts, type Row, type Sections, type View } from './page_sections.ts';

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

function owner(el: HTMLElement) {
  const row = el.closest('tr');
  const key = el.closest<HTMLElement>('[data-row]')?.dataset.row;
  if (key) return key;
  const table = el.closest<HTMLElement>('[data-table]')?.dataset.table;
  if (table) return [table, el.closest<HTMLElement>('[data-object]')?.dataset.object].filter(Boolean).join(' / ');
  if (row) {
    const first = row.parentElement?.querySelector('tr');
    const time = first?.querySelector('time');
    if (time) return text(first?.querySelector('th')) + ' / ' + text(time);
    return 'row ' + row.rowIndex;
  }
  return '';
}

function context(el: HTMLElement, path = owner(el), caption = label(el)) {
  const property = el.closest<HTMLElement>('[data-property]')?.dataset.property;
  const subject = property && document.querySelector('[data-subject] [aria-current=true]')?.closest<HTMLElement>('[data-subject]');
  return [path, subject && subject.dataset.subject, property, caption].filter(Boolean).join(' / ');
}

// The editor exposes SI field names. Specific compound units must win over
// their suffixes (in particular kg·m² and N·m over m). Never infer from a value.
const fieldUnits = [
  ['kilogram_square_meters', 'kg·m²'], ['newton_meters', 'N·m'], ['newton_meters_per_radian', 'N·m/rad'],
  ['newton_meter_seconds_per_radian', 'N·m·s/rad'], ['newton_metre_seconds_per_radian', 'N·m·s/rad'],
  ['newtons_per_meter', 'N/m'], ['newton_seconds_per_meter', 'N·s/m'], ['newtons', 'N'],
  ['meters_per_second_squared', 'm/s²'], ['meters_per_second', 'm/s'], ['radians_per_second', 'rad/s'],
  ['kilograms', 'kg'], ['meters', 'm'], ['radians', 'rad'], ['seconds', 's'], ['nanoseconds', 'ns'],
] as const;

function propertyTitle(el: HTMLElement, name: string) {
  const unit = fieldUnits.find(([suffix]) => name.endsWith('_' + suffix))?.[1];
  const numeric = el.querySelector('input[inputmode=decimal]:not([aria-description]),input[type=number]');
  return 'property ' + name + (unit ? ' · unit from field: ' + unit : numeric ? ' · unit unspecified 未标单位' : '');
}

type Target = { el: HTMLElement; context: string; value: string; tableSize?: number };
export type Reading = {
  surface: HTMLElement; title: string; page: string; targets: Map<number, Target>;
  sections: Sections; parts: Parts; view?: View;
  numbers: WeakMap<HTMLElement, { id: number; context: string }>;
};
let nextNumber = 1;

export function readPage(previous?: Reading, requested?: View, refresh = false): Reading {
  const surface = modal() ?? document.body;
  const title = pageTitle();
  const same = previous?.surface === surface && previous.title === title;
  const targets = new Map<number, Target>();
  // Reuse numbers only for the same DOM control and owner. Only controls
  // actually reported in this view may be operated, even after a search.
  const numbers = same ? previous.numbers : new WeakMap<HTMLElement, { id: number; context: string }>();
  const sections: Sections = new Map();
  function area(name: string, heading = '') {
    if (!sections.has(name)) sections.set(name, { heading, rows: [] });
    return sections.get(name)!;
  }
  const page = area('page');
  const selected = document.querySelector<HTMLElement>('[data-subject] [aria-current=true]');
  const intro = [title];
  if (surface !== document.body) intro.push('Dialog · ' + surface.getAttribute('aria-label'));
  else if (selected && shown(selected)) intro.push('Selected · ' + selected.closest<HTMLElement>('[data-subject]')!.dataset.subject);
  let tables = 0;

  function walk(el: HTMLElement, row?: Row) {
    if (el.matches('script, style, template, [hidden], [inert], [aria-hidden=true], ' + assistantSelector)) return;
    const style = getComputedStyle(el);
    if (style.display === 'none' || style.visibility !== 'visible') return;
    if (el instanceof HTMLTableElement) {
      const columns = Array.from(el.tHead?.querySelectorAll('th') ?? [], th => th.ariaLabel || text(th));
      const table = area('table' + ++tables, [el.ariaLabel, ...columns].filter(Boolean).join(' | '));
      for (const body of el.tBodies) {
        for (const tr of body.rows) {
          // A computation and its expanded details share one tbody.
          const details = tr.cells.length === 1 && tr.cells[0]!.colSpan > 1 && tr.sectionRowIndex > 0;
          walk(tr, details ? table.rows.at(-1) : addRow(table, tr));
        }
      }
      return;
    }
    if (el.dataset.row) row = addRow(area('tree', 'Model tree 模型树'), el);
    if (el.dataset.property) row = addRow(area('fields', 'Properties 属性'), el);
    if (el.matches('figure[data-table]')) row = addRow(area('plots', 'Cursor readings 游标读数'), el);
    if (el.matches('[data-object] > button, [data-object] > label')) row = addRow(area('channels', 'Quantities 物理量'), el);
    if (el.matches('li, [role=option]')) row = addRow(area('items'), el);
    if (el.matches('[role=alert]')) row = addRow(area('alerts'), el);
    const emit = (line: string) => {
      const item = row ?? addRow(page, el);
      item.lines.push(line);
      return item;
    };
    if (el.matches('canvas')) {
      emit(`[visual] ${el.ariaLabel ?? '3D'}`);
      return;
    }
    if (el.matches(controls)) {
      if (!shown(el)) return;
      const path = owner(el);
      const caption = label(el);
      const contextText = context(el, path, caption);
      const prior = numbers.get(el);
      const id = prior?.context === contextText ? prior.id : nextNumber++;
      numbers.set(el, { id, context: contextText });
      const value = valueOf(el);
      const role = el.getAttribute('role') || (el instanceof HTMLInputElement ? el.type : el.localName);
      const options = el instanceof HTMLSelectElement ? 'options=' + JSON.stringify(Array.from(el.options, o => text(o))) : '';
      const state = [disabled(el) && 'disabled', el.hasAttribute('readonly') && 'readonly',
        el.getAttribute('aria-invalid') === 'true' && 'invalid', document.activeElement === el && 'focused'];
      const property = el.closest<HTMLElement>('[data-property]')?.dataset.property;
      const location = path || (role === 'button' && property);
      const needsLocation = location && location !== caption && !(path.startsWith('row ') && /\[\d+\]$/.test(caption));
      const line = [`[${id}]`, role, caption, value, ...state, options, needsLocation && '· ' + location].filter(Boolean).join(' ');
      emit(line).ids.push(id);
      if (document.activeElement === el || el.getAttribute('aria-current') === 'true') {
        intro.push((document.activeElement === el ? 'Focus' : 'Current') + ' · ' + (location || caption).slice(0, 160));
      }
      targets.set(id, { el, context: contextText, value, tableSize: el.closest('table')?.rows.length });
      return;
    }
    if (el.dataset.property) emit(propertyTitle(el, el.dataset.property));
    if (el.matches('section, nav, main, [role=group], [role=alert], output') && el.ariaLabel) emit(el.ariaLabel);
    if (el instanceof HTMLLabelElement && el.parentElement?.hasAttribute('data-object') && el.control) {
      // The checkbox label already includes the quantity, frame and unit.
      walk(el.control, row);
      return;
    }
    for (const child of contents(el)) {
      if (typeof child === 'string') {
        const value = words(child);
        if (value) emit(value);
      } else {
        if (el instanceof HTMLDetailsElement && !el.open && child.tagName !== 'SUMMARY') continue;
        if (child instanceof HTMLElement) walk(child, row);
        else if (child.ariaLabel) emit('[visual] ' + child.ariaLabel);
      }
    }
  }
  walk(surface);
  const delta = same && !refresh;
  const view = requested ?? (delta ? previous.view : undefined);
  const { body, parts, ids } = present(sections, view, delta ? previous.parts : undefined);
  if (same) {
    for (const [name, table] of sections) {
      if (!name.startsWith('table')) continue;
      const old = previous.sections.get(name);
      if (old && (old.heading !== table.heading || old.rows.length !== table.rows.length ||
          table.rows.some((row, index) => row.lines.join('\n') !== old.rows[index]!.lines.join('\n')))) {
        intro.push(name + ' changed · 表格已变化，请按当前行重新定位');
      }
    }
  }
  for (const id of targets.keys()) if (!ids.has(id)) targets.delete(id);
  return { surface, title, page: [...intro, body].join('\n'), targets, sections, parts, view, numbers };
}

export function currentTarget(reading: Reading, id: number) {
  const target = reading.targets.get(id);
  if (!target || reading.surface !== (modal() ?? document.body) || reading.title !== pageTitle() ||
    !reading.surface.contains(target.el) || !shown(target.el) || target.context !== context(target.el) ||
    target.tableSize !== target.el.closest('table')?.rows.length ||
    target.value !== valueOf(target.el)) throw new Error('Target changed · 页面或目标已变化，需要重新读页');
  if (disabled(target.el)) throw new Error('Disabled · 目标控件已禁用');
  return target.el;
}

export function readBack(el: HTMLElement) {
  return el.isConnected && shown(el) ? [label(el), valueOf(el)].filter(Boolean).join(' ') : 'No longer shown · 原控件已离开页面';
}
