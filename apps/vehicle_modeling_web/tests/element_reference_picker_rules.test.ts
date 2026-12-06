import assert from 'node:assert/strict';
import { test } from 'node:test';

import { choicesShowKind, referenceChoices, referenceText, type ReferenceDescription } from '../src/ui/element_reference_picker_rules.ts';

const body = { kind: 'kind_body', name: 'body_a' };
const origin = { kind: 'kind_frame', name: 'world', builtin: true, title: { en: 'World origin', zh: '世界原点' } };
const frame = { kind: 'kind_frame', name: 'pair.left/part/end' };
const candidates = [origin, frame, body];
const field: ReferenceDescription = {
  name: 'to', title: { en: 'To', zh: '对端' }, editable: true, section: null,
  valueKind: 'element_reference', referencedKinds: ['kind_body'], candidates, optional: false,
};

test('the choices are exactly the candidates in service order, including an empty list', () => {
  assert.deepEqual(referenceChoices(candidates, field, ''), candidates);
  assert.deepEqual(referenceChoices([], field, ''), []);
});

test('the picker searches both the stored name and the displayed title', () => {
  assert.equal(referenceText(origin), 'World origin 世界原点');
  for (const filter of [' world ', 'ORIGIN', '世界原点'])
    assert.deepEqual(referenceChoices(candidates, field, filter), [origin]);
  assert.equal(referenceText(frame), frame.name);
  assert.deepEqual(referenceChoices(candidates, field, 'PART/END'), [frame]);
});

test('none is offered first only for an optional field with no search text', () => {
  const optional = { ...field, optional: true };
  assert.deepEqual(referenceChoices(candidates, optional, ''), [null, ...candidates]);
  assert.deepEqual(referenceChoices(candidates, optional, 'body'), [body]);
  assert.deepEqual(referenceChoices([], optional, ''), [null]);
});

test('a choice shows its kind where the property may name more than one kind', () => {
  assert.equal(choicesShowKind({ ...field, referencedKinds: ['kind_frame', 'kind_body'] }), true);
  assert.equal(choicesShowKind(field), false);
});
