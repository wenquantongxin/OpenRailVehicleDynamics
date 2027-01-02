// Keep related controls together. A slice of a table always includes its
// headings, and a long list never consumes the allowance of the other panes.
export type Row = { anchor: HTMLElement; lines: string[]; ids: number[] };
export type Section = { heading: string; rows: Row[] };
export type Sections = Map<string, Section>;
export type View = { name: string; start: number; query?: string };
export type Parts = Map<string, { title: string; body: string[] }>;

export function addRow(section: Section, anchor: HTMLElement): Row {
  const row = { anchor, lines: [], ids: [] };
  section.rows.push(row);
  return row;
}

export function requestedView(value: string, sections: Sections, previous?: View): View | undefined {
  if (!value.trim()) return;
  const [name, number = '1', extra] = value.trim().split(/\s+/);
  const start = Number(number);
  const query = name === 'matches' ? previous?.query : undefined;
  if (!name || extra || !Number.isSafeInteger(start) || start < 1 || !sections.has(name)) {
    throw new Error('Use an area and a row, e.g. table1 400 · 请指定当前区域和起始行');
  }
  if (start > sections.get(name)!.rows.length) throw new Error('Row outside current range · 超出当前行数');
  return { name, start, query };
}

function matches(sections: Sections, query: string): Section {
  const result: Section = { heading: JSON.stringify(query), rows: [] };
  const needle = query.toLowerCase();
  for (const [name, section] of sections) {
    section.rows.forEach((row, index) => {
      if (row.lines.join(' ').toLowerCase().includes(needle)) {
        result.rows.push({ ...row, lines: [name + ' ' + (index + 1) + ' ' + section.heading, ...row.lines] });
      }
    });
  }
  return result;
}

// Long input values, paths and option lists can be read in full without
// flooding the first view. Keep their control in its original row.
function splitLongLines(sections: Sections) {
  let n = 0;
  for (const [area, section] of Array.from(sections)) {
    for (const [index, row] of section.rows.entries()) {
      row.lines = row.lines.map(line => {
        if (line.length <= 2048) return line;
        const name = 'text' + ++n;
        const chunks = line.match(/[\s\S]{1,2048}/gu)!;
        sections.set(name, { heading: `text chunks · ${area} ${index + 1}`, rows: chunks.map(chunk =>
          ({ anchor: row.anchor, lines: [chunk], ids: row.ids })) });
        return line.slice(0, 160) + '… (' + line.length + ' chars, read "' + name + ' 1")';
      });
    }
  }
}

export function present(sections: Sections, view?: View, previous?: Parts) {
  splitLongLines(sections);
  if (view?.query) sections.set('matches', matches(sections, view.query));
  const parts: Parts = new Map();
  const ids = new Set<number>();
  const priority = sections.get(view?.name ?? '');
  const lines: string[] = [];
  if (view && !priority) lines.push('Area changed · 区域已变化');
  for (const [name, section] of sections) {
    const { heading, rows } = section;
    const focused = section === priority;
    if (name.startsWith('text') && !focused) continue;
    const first = view?.name === name && view.start <= rows.length ? view.start - 1 : 0;
    const body: string[] = [];
    let chars = 0;
    let end = first;
    const limit = name === 'page' ? 8000 : focused || !priority ? 7200 : 1600;
    while (end < rows.length && (name === 'page' || end - first < 30)) {
      const row = rows[end]!;
      const text = row.lines.join('\n');
      if (chars && chars + text.length > limit) break;
      row.ids.forEach(id => ids.add(id));
      body.push(name === 'page' ? text : '· ' + (end + 1) + '\n' + text);
      chars += text.length;
      end++;
    }
    const range = rows.length ? (first + 1) + '–' + end + '/' + rows.length : '0/0';
    let back = first;
    let size = 0;
    while (back && first - back < 30) {
      const length = rows[back - 1]!.lines.join('\n').length;
      if (size && size + length > limit) break;
      size += length;
      back--;
    }
    const before = first ? ' previous: read "' + name + ' ' + (back + 1) + '"' : '';
    const next = end < rows.length ? ' next: read "' + name + ' ' + (end + 1) + '"' : '';
    const title = [name, range, heading].filter(Boolean).join(' · ') + before + next;
    parts.set(name, { title, body });
  }
  if (previous) {
    const removed = [...previous.keys()].filter(name => !parts.has(name));
    lines.push('Changes · 仅列变化，其他编号仍有效。read "" 重新概览。');
    if (removed.length) lines.push('Closed · 已移除 ' + removed.join(', '));
  }
  for (const [name, { title, body }] of parts) {
    const old = previous?.get(name);
    if (old?.title !== title) {
      lines.push(title, ...body);
      continue;
    }
    // Keep the small page chrome together. Patch numbered sections by row
    // only when the range and headings still match the last observation.
    const changes = body.filter((line, index) => line !== old.body[index]);
    if (!changes.length) continue;
    if (name === 'page') lines.push(title, ...body);
    else lines.push(title + ' · changed rows only', ...changes);
  }
  if (previous && lines.length === 1) lines.push('Unchanged · 当前读数未变');
  return { body: lines.join('\n'), parts, ids };
}
