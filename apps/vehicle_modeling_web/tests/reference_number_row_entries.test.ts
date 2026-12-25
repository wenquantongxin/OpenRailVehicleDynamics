import assert from 'node:assert/strict';
import { test } from 'node:test';

import { readElementKinds, readProperties }
  from '../src/service/vehicle_modeling_service_protocol.ts';
import { blankEntries, readCreationForm } from '../src/ui/element_creation_form_rules.ts';
import {
  exchangeRows, readReferenceNumberRows, rowEntriesOf,
} from '../src/ui/reference_number_row_entries.ts';
import { afterAnswer, afterCommit, afterTyping, restingField }
  from '../src/ui/typed_property_field_commit_rules.ts';

const title = { en: 'Weights', zh: '权重' };
const candidates = [{ kind: 'item', name: 'left' }, { kind: 'item', name: 'unit/right' }];
const description = {
  name: 'weights', title, section: null, editable: true, value_kind: 'reference_number_rows',
  referenced_kinds: ['item'], candidates, row_fields: ['source', 'weight'],
  row_field_titles: { source: { en: 'Source', zh: '来源' }, weight: title },
};
const fields = ['source', 'weight'] as const;
const current = [{ weight: -1.5, source: 'left' }, { weight: 3, source: 'unit/right' }];

test('the service supplies the two column names and the scoped choices for both forms', () => {
  const [property] = readProperties({ properties: [{ ...description, value: current }] });
  assert.ok(property?.valueKind === 'reference_number_rows' && property.editable);
  assert.deepEqual(property.candidates, candidates);
  assert.deepEqual(property.value, current);
  const [kind] = readElementKinds({ element_kinds: [
    { kind: 'group', title, attachment: null, properties: [description] },
  ] });
  assert.ok(kind);
  const entries = blankEntries(kind, {});
  const field = entries.weights;
  assert.ok(field?.valueKind === 'reference_number_rows');
  assert.deepEqual(field.description.candidates, candidates);
  assert.deepEqual(readCreationForm(kind, {}, entries),
    { outcome: 'unreadable', property: 'weights', at: 0 });
  const rows = rowEntriesOf(current, fields);
  assert.deepEqual(readCreationForm(kind, {}, { weights: { ...field, rows } }),
    { outcome: 'ready', name: '', properties: { weights: current } });
});

test('reordering moves both cells, exchanging references keeps the numbers in place', () => {
  const rows = rowEntriesOf(current, fields);
  const moved = exchangeRows(rows, 0, 1);
  assert.deepEqual(readReferenceNumberRows(moved, fields, current),
    { outcome: 'changed', value: [current[1], current[0]] });
  const swapped = rows.map((row, index) => ({ ...row, reference: moved[index]!.reference }));
  assert.deepEqual(readReferenceNumberRows(swapped, fields, current), {
    outcome: 'changed',
    value: [{ source: 'unit/right', weight: -1.5 }, { source: 'left', weight: 3 }],
  });
  assert.deepEqual(readReferenceNumberRows(rows, fields, current), { outcome: 'unchanged' });
  assert.deepEqual(readReferenceNumberRows([], fields, current), { outcome: 'changed', value: [] });
});

test('bad numbers point to the input, a refusal retains every choice and the typed text', () => {
  const read = (rows: ReturnType<typeof rowEntriesOf>) =>
    readReferenceNumberRows(rows, fields, current);
  const [first] = rowEntriesOf(current, fields);
  assert.ok(first);
  for (const text of ['', '1e999', 'NaN']) {
    assert.deepEqual(read([first, { ...first, text }]), { outcome: 'unreadable', at: 1 });
  }
  const repeated = [first, { ...first, text: '3.00e+0' }];
  const edit = afterCommit(afterTyping(restingField, repeated), read);
  assert.deepEqual(edit.send?.value, [current[0], { source: 'left', weight: 3 }]);
  assert.deepEqual(afterAnswer(edit.state, false).entry, repeated);
  assert.deepEqual(afterAnswer(edit.state, true), restingField);
});
