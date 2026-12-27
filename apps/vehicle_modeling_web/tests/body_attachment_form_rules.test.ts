import assert from 'node:assert/strict';
import { test } from 'node:test';

import { readElementKinds, readProperties, type ElementKindDescription, type PropertyReading, type RotationReading } from '../src/service/vehicle_modeling_service_protocol.ts';
import {
  attachmentChoices,
  bodyKindAsked,
  entriesCarriedOver,
  entriesStartingFrom,
  jointKindAsked,
  refusalAboutJoint,
  sameAttachmentChoice,
  withReferenceChosen,
} from '../src/ui/body_attachment_form_rules.ts';
import { blankEntries, formProperties, readCreationForm } from '../src/ui/element_creation_form_rules.ts';
import { FakeVehicleModelingService, described, fakeVehicle } from './fake_vehicle_modeling_service.ts';

// What the fields stating how a body is attached ask for, and where they
// start: free or a joint kind; the joint's fields without its end on a body
// not created yet; the body's properties only a free body has only while free
// is chosen; a joint taking another's place starting from the other's values
// of the same name and value kind.

const kinds = readElementKinds({
  element_kinds: fakeVehicle().kinds.map((kind) => ({
    ...kind,
    properties: kind.properties.map(described),
    attachment: kind.attachment ?? null,
  })),
});
const bodyKind = kinds.find((kind) => kind.kind === 'kind_body')!;
const description = bodyKind.attachment!;
const hingeKind = kinds.find((kind) => kind.kind === 'kind_hinge')!;
const weldKind = kinds.find((kind) => kind.kind === 'kind_weld')!;
const names = (kind: typeof hingeKind) => formProperties(kind).map((property) => property.name);

test('the choices are free, where it is offered, then each joint kind, where a joint is', () => {
  assert.deepEqual(attachmentChoices(description, true, true), [{ free: true }, { jointKind: 'kind_hinge' }, { jointKind: 'kind_weld' }]);
  assert.deepEqual(attachmentChoices(description, false, true), [{ jointKind: 'kind_hinge' }, { jointKind: 'kind_weld' }]);
  assert.deepEqual(attachmentChoices(description, true, false), [{ free: true }]);
  assert.equal(sameAttachmentChoice({ jointKind: 'kind_hinge' }, { jointKind: 'kind_hinge' }), true);
  assert.equal(sameAttachmentChoice({ jointKind: 'kind_hinge' }, { jointKind: 'kind_weld' }), false);
  assert.equal(sameAttachmentChoice({ free: true }, { jointKind: 'kind_weld' }), false);
  assert.equal(sameAttachmentChoice(null, { free: true }), false);
});

test('a new body is asked for the properties only a free body has only while free is chosen', () => {
  assert.deepEqual(names(bodyKindAsked(bodyKind, description, { free: true })), ['name', 'size_quantity', 'offset_quantity', 'turn_quantity']);
  assert.deepEqual(names(bodyKindAsked(bodyKind, description, { jointKind: 'kind_hinge' })), ['name', 'size_quantity']);
  const entries = {
    ...blankEntries(bodyKind, {}),
    offset_quantity: { valueKind: 'vector3' as const, texts: ['1', '2', '3'] },
    turn_quantity: { valueKind: 'rotation' as const, texts: ['0', '0', '1'] },
  };
  assert.deepEqual(readCreationForm(bodyKindAsked(bodyKind, description, { jointKind: 'kind_hinge' }), {}, entries), { outcome: 'ready', name: '', properties: {} }, 'nor sent');
});

test('a joint’s fields leave out its end on the body for a body not created yet, which is that end', () => {
  assert.deepEqual(names(jointKindAsked(hingeKind, description, false)), ['name', 'end_parent', 'axis_quantity']);
  assert.deepEqual(names(jointKindAsked(hingeKind, description, true)), ['name', 'end_parent', 'end_child', 'axis_quantity']);
});

test('a joint taking another’s place starts from its values of the same name and value kind, its name included', async () => {
  const service = new FakeVehicleModelingService({ '/fake/vehicle.json': fakeVehicle() });
  await service.send('open_vehicle', { vehicle_definition_path: '/fake/vehicle.json', visual_definition_path: null });
  const answer = await service.send('get_properties', { subject: { element: { kind: 'kind_hinge', name: 'hinge_b' } } });
  assert.ok(answer.ok);
  const hingeValues = readProperties(answer.result);
  const sameKind = entriesStartingFrom(hingeKind, hingeValues);
  assert.deepEqual(readCreationForm(hingeKind, {}, sameKind), {
    outcome: 'ready',
    name: 'hinge_b',
    properties: { end_parent: 'frame_a', end_child: 'body_b', axis_quantity: [0, 1, 0] },
  });
  const otherKind = entriesStartingFrom(weldKind, hingeValues);
  assert.deepEqual(
    readCreationForm(weldKind, {}, otherKind),
    { outcome: 'ready', name: 'hinge_b', properties: { end_parent: 'frame_a', end_child: 'body_b' } },
    'the weld’s axis is a number, the hinge’s three: it starts empty, and so does what the hinge has not',
  );
  assert.deepEqual(entriesStartingFrom(weldKind, []), blankEntries(weldKind, {}));
});

test('a form changing from one joint kind to another keeps what was entered of the same name and value kind', () => {
  const entered = {
    ...blankEntries(hingeKind, {}),
    name: { valueKind: 'element_name' as const, text: 'held' },
    axis_quantity: { valueKind: 'vector3' as const, texts: ['1', '0', '0'] },
  };
  const chosen = withReferenceChosen(entered, 'end_parent', 'frame_a');
  assert.deepEqual(readCreationForm(weldKind, {}, entriesCarriedOver(weldKind, chosen)), { outcome: 'ready', name: 'held', properties: { end_parent: 'frame_a' } });
  assert.deepEqual(withReferenceChosen(chosen, 'end_parent', 'body_a'), chosen, 'a choice made is kept');
});

test('a rotation starts from another’s angles and is kept across kinds as a vector is; one whose record holds no rotation starts empty', () => {
  const turnable = (kind: string): ElementKindDescription => ({
    kind,
    title: { en: kind, zh: kind },
    attachment: null,
    properties: [
      { name: 'name', title: { en: 'Name', zh: '名称' }, valueKind: 'element_name', editable: true, section: null },
      { name: 'turn', title: { en: 'Turn', zh: '转角' }, valueKind: 'rotation', editable: true, section: null },
    ],
  });
  const named: PropertyReading = { name: 'name', title: { en: 'Name', zh: '名称' }, valueKind: 'element_name', editable: true, section: null, value: 'turned' };
  const turn = (value: RotationReading): PropertyReading => ({ name: 'turn', title: { en: 'Turn', zh: '转角' }, valueKind: 'rotation', editable: true, section: null, value });
  const quarterTurn: RotationReading = { matrixRows: [[0, -1, 0], [1, 0, 0], [0, 0, 1]], rollPitchYawRadians: [0, 0, 1.5] };
  const started = entriesStartingFrom(turnable('kind_a'), [named, turn(quarterTurn)]);
  const sent = { outcome: 'ready', name: 'turned', properties: { turn: { roll_pitch_yaw_radians: [0, 0, 1.5] } } };
  assert.deepEqual(readCreationForm(turnable('kind_a'), {}, started), sent);
  assert.deepEqual(readCreationForm(turnable('kind_b'), {}, entriesCarriedOver(turnable('kind_b'), started)), sent);
  const noRotation: RotationReading = { matrixRows: [[1, 0, 0], [0, 1, 0], [0, 0, 2]], rollPitchYawRadians: null };
  assert.deepEqual(readCreationForm(turnable('kind_a'), {}, entriesStartingFrom(turnable('kind_a'), [named, turn(noRotation)])), {
    outcome: 'ready',
    name: 'turned',
    properties: {},
  });
});

test('a refusal is about the joint when it names an element of the joint kind chosen, and about the body otherwise', () => {
  const aboutJoint = { subject: { element: { kind: 'kind_hinge', name: 'hinge_c' } }, property: 'end_parent', message: 'a loop', messageZh: null };
  assert.equal(refusalAboutJoint(aboutJoint, 'kind_hinge'), true);
  assert.equal(refusalAboutJoint(aboutJoint, 'kind_weld'), false);
  assert.equal(refusalAboutJoint(aboutJoint, null), false);
  assert.equal(refusalAboutJoint({ subject: { element: { kind: 'kind_body', name: 'body_b' } }, property: null, message: 'named', messageZh: null }, 'kind_hinge'), false);
});
