import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  isRotationByAngles,
  readAnswer,
  readAttachment,
  readCreatedElement,
  readEditedSubject,
  readElementKinds,
  readModelTree,
  readPreview,
  readSequencePlot,
  readTimeCurvePlot,
  readSequenceTable,
  readProperties,
  readSelectionProperties,
  readRemovedElements,
  readServiceSessionDescription,
  readVehicleProjectNames,
  readVisualGeometry,
  rotationByAngles,
  sameSubject,
  subjectKey,
} from '../src/service/vehicle_modeling_service_protocol.ts';
import { described, fakeTitle, fakeVehicle } from './fake_vehicle_modeling_service.ts';

// Answers are read leniently, but what the interface uses must be there.

/** The object without the key: a field the service left out. */
function without(object: object, key: string): Record<string, unknown> {
  const { [key]: _, ...rest } = object as Record<string, unknown>;
  return rest;
}

/** The fake vehicle's kinds as describe_element_kinds states them: every description with its section and every kind with its attachment, null included. */
function describedKinds() {
  return fakeVehicle().kinds.map((kind) => ({
    ...kind,
    properties: kind.properties.map(described),
    attachment: kind.attachment ?? null,
  }));
}

test('an accepted answer carries the session envelope and a refused one the service’s reason', () => {
  const accepted = readAnswer({ id: 3, ok: true, revision: 4, can_undo: true, can_redo: false, has_unsaved_changes: true, result: {}, extra: 'ignored' });
  assert.deepEqual(accepted, { ok: true, session: { revision: 4, canUndo: true, canRedo: false, hasUnsavedChanges: true }, result: {} });
  assert.throws(() => readAnswer({ ok: true, revision: 4, can_undo: true, can_redo: false, result: {} }), /has_unsaved_changes is missing/);
  const refused = readAnswer({ id: 3, ok: false, error: { subject: { element: { kind: 'kind_a', name: 'a' } }, property: 'p', message: 'no', message_zh: '不行' } });
  assert.deepEqual(refused, { ok: false, refusal: { subject: { element: { kind: 'kind_a', name: 'a' } }, property: 'p', message: 'no', messageZh: '不行' } });
  const aboutSettings = readAnswer({ id: 4, ok: false, error: { subject: { settings: 'made_up_word' }, property: 'p', message: 'read-only', message_zh: null } });
  assert.deepEqual(aboutSettings, { ok: false, refusal: { subject: { settings: 'made_up_word' }, property: 'p', message: 'read-only', messageZh: null } });
  assert.deepEqual(readAnswer({ id: 5, ok: false, error: { subject: null, property: null, message: 'no', message_zh: null } }), { ok: false, refusal: { subject: null, property: null, message: 'no', messageZh: null } });
  assert.throws(() => readAnswer({ id: 6, ok: false, error: { element: null, property: null, message: 'no' } }), /subject is missing/);
  assert.throws(() => readAnswer({ ok: true, revision: 4, can_undo: true, result: {} }), /can_redo is missing/);
});

test('an answer while nothing is open has no session: its four session fields are null', () => {
  const answer = readAnswer({ id: 1, ok: true, revision: null, can_undo: null, can_redo: null, has_unsaved_changes: null, result: { open: false } });
  assert.deepEqual(answer, { ok: true, session: null, result: { open: false } });
});

test('get_session says whether a vehicle is open and with which project file, if any', () => {
  assert.deepEqual(readServiceSessionDescription({ open: false }), { open: false });
  assert.deepEqual(readServiceSessionDescription({ open: true, vehicle_project_file: null }), { open: true, vehicleProjectFile: null, sourceFile: null, modelOnly: false });
  assert.deepEqual(readServiceSessionDescription({ open: true, vehicle_project_file: { directory: '/somewhere/projects', name: 'mine' } }), {
    open: true,
    vehicleProjectFile: { directory: '/somewhere/projects', name: 'mine' },
    sourceFile: null, modelOnly: false,
  });
  assert.deepEqual(readServiceSessionDescription({ open: true, vehicle_project_file: null, source_file: '/models/assembly.json', model_only: true }), {
    open: true, vehicleProjectFile: null, sourceFile: '/models/assembly.json', modelOnly: true,
  });
  assert.throws(() => readServiceSessionDescription({ open: true }), /vehicle_project_file is missing/);
  assert.throws(() => readServiceSessionDescription({ open: true, vehicle_project_file: { directory: '/somewhere/projects' } }), /name is missing/);
});

test('a folder lists its project names as given', () => {
  assert.deepEqual(readVehicleProjectNames({ vehicle_projects: ['a', 'b.c', 'd-e'] }), ['a', 'b.c', 'd-e']);
  assert.throws(() => readVehicleProjectNames({ vehicle_projects: [1] }), /not a string/);
});

test('visual geometry gives the drawable parts, their current owners and any problems by name', () => {
  const element = { kind: 'sculpture', name: 'figure' };
  const body = { kind: 'kind_body', name: 'body' };
  const wire = { element, body, shape: 'axes', origin_in_body_frame_meters: [1, 2, 3], length_meters: 1.5 };
  assert.deepEqual(readVisualGeometry({ parts: [wire], wheel_sections: [], problems: ['missing owner'] }), {
    parts: [{ element, body, kind: 'axes', originInBodyFrameMeters: [1, 2, 3], lengthMeters: 1.5 }], wheelSections: new Map(), problems: ['missing owner'],
  });
  assert.throws(() => readVisualGeometry({ parts: [{ ...wire, body: undefined }], wheel_sections: [], problems: [] }), /body.kind is missing/);
});

const title = { en: 'Quantity', zh: '量' };
const origin = { kind: 'frame', name: 'world', builtin: true, title: { en: 'World origin', zh: '世界原点' } };

test('instance addresses preserve their segments and remain distinct from element addresses', () => {
  const instance = { instance: 'assembly/part.with.dots' };
  assert.deepEqual(readEditedSubject({ subject: instance }), instance);
  assert.equal(sameSubject(instance, { instance: 'assembly/part.with.dots' }), true);
  assert.equal(sameSubject(instance, { instance: 'assembly/part/with.dots' }), false);
  const element = { element: { kind: 'kind_a', name: instance.instance } };
  assert.notEqual(subjectKey(instance), subjectKey(element));
  assert.equal(sameSubject(instance, element), false);
});
test('a child can have editable properties while its removal belongs to the parent', () => {
  const selection = readSelectionProperties({ can_remove: false, attachment: null, properties: [
    { name: 'end', title, value_kind: 'element_reference', referenced_kinds: ['frame'], optional: false,
      section: null, editable: true, value: 'nested/frame', candidates: [{ kind: 'frame', name: 'nested/frame' }] },
  ] });
  assert.equal(selection.canRemove, false);
  assert.equal(selection.properties[0]?.editable, true);
  const end = selection.properties[0]!;
  assert.ok(end.valueKind === 'element_reference');
  assert.deepEqual(end.candidates, [{ kind: 'frame', name: 'nested/frame' }]);
});
const sideTitles = { left: { en: 'Left', zh: '左侧' }, right: { en: 'Right', zh: '右侧' } };
const curveTitles = { speed: { en: 'Speed', zh: '速度' }, push: { en: 'Force', zh: '力' } };

test('every value kind is read with its shape and what its description says, and an absent value is null', () => {
  const sectioned = { section: { en: 'A section', zh: '一节' } };
  const axes = [{ en: 'Station', zh: '里程' }, { en: 'Lateral', zh: '横向' }, { en: 'Vertical', zh: '竖向' }];
  const properties = readProperties({
    properties: [
      { name: 'n', title, value_kind: 'number', editable: true, section: null, value: 1.5e-12 },
      { name: 'absent', title, value_kind: 'number', editable: false, section: null, value: null },
      { name: 'v', title, value_kind: 'vector3', editable: true, section: null, component_titles: axes, value: [1, 2, 3] },
      { name: 'r', title, value_kind: 'rotation', editable: true, section: null, value: { matrix_rows: [[0, -1, 0], [1, 0, 0], [0, 0, 1]], roll_pitch_yaw_radians: [0, 0, 1.5] } },
      { name: 'own', title, value_kind: 'element_name', editable: true, section: null, value: 'frame_a' },
      { name: 'to', title, value_kind: 'element_reference', editable: true, section: null, referenced_kinds: ['kind_a', 'kind_b'], candidates: [origin], optional: false, value: 'world' },
      { name: 'maybe', title, value_kind: 'element_reference', editable: true, section: null, referenced_kinds: ['kind_c'], candidates: [], optional: true, value: null },
      { name: 't', title, value_kind: 'token', editable: true, section: null, choices: ['left', 'right'], choice_titles: sideTitles, value: 'right' },
      { name: 'c', title, value_kind: 'saturated_piecewise_linear_damper_curve', editable: true, section: null, row_fields: ['speed', 'push'], row_field_titles: curveTitles, value: [{ push: 30, speed: 0.1, extra: 1 }] },
      { name: 'empty', title, value_kind: 'saturated_piecewise_linear_damper_curve', editable: true, section: null, row_fields: ['speed', 'push'], row_field_titles: curveTitles, value: [] },
      { name: 'words', title, value_kind: 'text', editable: false, ...sectioned, value: 'shown as it is: /a/path.txt' },
      { name: 'no_words', title, value_kind: 'text', editable: false, ...sectioned, value: null },
    ],
  });
  assert.deepEqual(properties[0]?.title, title);
  assert.deepEqual(
    properties.slice(-2).map(({ name, section }) => [name, section]),
    [
      ['words', { en: 'A section', zh: '一节' }],
      ['no_words', { en: 'A section', zh: '一节' }],
    ],
  );
  assert.deepEqual(
    properties.map(({ name: _, title: _title, editable: __, section: ___, ...rest }) => rest),
    [
      { valueKind: 'number', value: 1.5e-12 },
      { valueKind: 'number', value: null },
      { valueKind: 'vector3', componentTitles: axes, value: [1, 2, 3] },
      { valueKind: 'rotation', value: { matrixRows: [[0, -1, 0], [1, 0, 0], [0, 0, 1]], rollPitchYawRadians: [0, 0, 1.5] } },
      { valueKind: 'element_name', value: 'frame_a' },
      { valueKind: 'element_reference', referencedKinds: ['kind_a', 'kind_b'], candidates: [origin], optional: false, value: 'world' },
      { valueKind: 'element_reference', referencedKinds: ['kind_c'], candidates: [], optional: true, value: null },
      { valueKind: 'token', choices: ['left', 'right'], choiceTitles: sideTitles, value: 'right' },
      { valueKind: 'saturated_piecewise_linear_damper_curve', rowFields: ['speed', 'push'], rowFieldTitles: curveTitles, value: [{ speed: 0.1, push: 30 }] },
      { valueKind: 'saturated_piecewise_linear_damper_curve', rowFields: ['speed', 'push'], rowFieldTitles: curveTitles, value: [] },
      { valueKind: 'text', value: 'shown as it is: /a/path.txt' },
      { valueKind: 'text', value: null },
    ],
  );
});

test('a value kind the interface cannot show, a missing description field or a value of the wrong shape fails loudly', () => {
  const option = { name: 't', title, value_kind: 'token', editable: true, section: null, choices: ['left'], value: 'left' };
  assert.throws(() => readProperties({ properties: [without(option, 'title')] }), /title is missing/);
  assert.throws(() => readProperties({ properties: [option] }), /choice_titles is missing/);
  assert.throws(() => readProperties({ properties: [{ ...option, choice_titles: {} }] }), /left is missing/);
  // A boolean is gone with the one property that held one: no property is true or false any more.
  for (const gone of ['wheel_side', 'quaternion', 'boolean']) {
    assert.throws(() => readProperties({ properties: [{ name: 'q', title, value_kind: gone, editable: false, section: null, value: 'a' }] }), new RegExp(gone));
  }
  assert.throws(() => readProperties({ properties: [{ name: 'n', title, value_kind: 'number', editable: true, value: 1 }] }), /section is missing/);
  assert.throws(() => readProperties({ properties: [{ name: 'v', title, value_kind: 'vector3', editable: true, section: null, component_titles: [], value: [1, 2] }] }), /three entries/);
  assert.throws(() => readProperties({ properties: [{ name: 'n', title, value_kind: 'number', section: null, value: 1 }] }), /editable is missing/);
  assert.throws(() => readProperties({ properties: [{ name: 'to', title, value_kind: 'element_reference', editable: true, section: null, optional: false, value: 'a' }] }), /referenced_kinds is missing/);
  assert.throws(() => readProperties({ properties: [{ name: 't', title, value_kind: 'token', editable: true, section: null, value: 'left' }] }), /choices is missing/);
  const curve = { name: 'c', title, value_kind: 'saturated_piecewise_linear_damper_curve', editable: true, section: null, row_fields: ['speed', 'push'], row_field_titles: curveTitles };
  assert.throws(() => readProperties({ properties: [{ ...curve, value: [{ speed: 1 }] }] }), /push is missing/);
  assert.throws(() => readProperties({ properties: [{ name: 'c', title, value_kind: curve.value_kind, editable: true, section: null, value: [] }] }), /row_fields is missing/);
});

test('a rotation is read as its matrix and the three angles in radians that give it, either part null where the record holds no rotation', () => {
  const rotation = (value: unknown) => ({ name: 'r', title, value_kind: 'rotation', editable: true, section: null, value });
  const quarterTurn = [
    [0, -1, 0],
    [1, 0, 0],
    [0, 0, 1],
  ];
  const noRotation = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 2],
  ];
  const read = readProperties({
    properties: [
      rotation({ matrix_rows: quarterTurn, roll_pitch_yaw_radians: [0, 0, 1.5707963267948966] }),
      rotation({ matrix_rows: noRotation, roll_pitch_yaw_radians: null }),
      rotation({ matrix_rows: null, roll_pitch_yaw_radians: null }),
      { ...rotation(null), editable: false },
    ],
  });
  assert.deepEqual(
    read.map((property) => property.value),
    [
      { matrixRows: quarterTurn, rollPitchYawRadians: [0, 0, 1.5707963267948966] },
      { matrixRows: noRotation, rollPitchYawRadians: null },
      { matrixRows: null, rollPitchYawRadians: null },
      null,
    ],
    'a matrix that is no rotation has no angles; a quaternion not of unit length has neither part; a subject without the rotation, no value',
  );
  assert.throws(() => readProperties({ properties: [rotation({ matrix_rows: quarterTurn })] }), /roll_pitch_yaw_radians is missing/);
  assert.throws(() => readProperties({ properties: [rotation({ roll_pitch_yaw_radians: [0, 0, 0] })] }), /matrix_rows is missing/);
  assert.throws(() => readProperties({ properties: [rotation(quarterTurn)] }), /matrix_rows is missing/, 'the three rows alone are the preview’s form, not a value’s');
  assert.throws(() => readProperties({ properties: [rotation({ matrix_rows: quarterTurn, roll_pitch_yaw_radians: [0, 0] })] }), /three entries/);
});

test('a rotation is sent as its three angles in radians and nothing else', () => {
  assert.deepEqual(rotationByAngles([0.5, -0.25, 3]), { roll_pitch_yaw_radians: [0.5, -0.25, 3] });
  assert.equal(isRotationByAngles(rotationByAngles([0, 0, 0])), true);
  for (const other of [[0, 0, 0], 'a name', null, 1, [{ speed: 1, push: 2 }]]) assert.equal(isRotationByAngles(other), false);
});

test('the element kinds are read with their titles and property descriptions, in the service’s order', () => {
  const described = describedKinds();
  const kinds = readElementKinds({ element_kinds: described });
  assert.deepEqual(
    kinds.map((kind) => kind.kind),
    described.map((kind) => kind.kind),
  );
  const interfaceKind = kinds.find((kind) => kind.kind === 'kind_interface')!;
  assert.deepEqual(interfaceKind.title, { en: 'Made-up interface', zh: '虚构接口' });
  assert.deepEqual(interfaceKind.properties.find((property) => property.name === 'hinge_ref'), {
    name: 'hinge_ref',
    title: fakeTitle('hinge_ref'),
    editable: true,
    section: null,
    valueKind: 'element_reference',
    referencedKinds: ['kind_hinge'],
    candidates: [],
    optional: true,
  });
  assert.deepEqual(kinds.find((kind) => kind.kind === 'kind_body')!.properties[1]!.section, { en: 'Size', zh: '大小' });
  assert.equal(
    kinds.flatMap((kind) => kind.properties).some((property) => 'value' in property),
    false,
  );
  assert.deepEqual(kinds.find((kind) => kind.kind === 'kind_body')!.attachment, {
    title: { en: 'Made-up holding', zh: '虚构挂接' },
    freeTitle: { en: 'Made-up loose', zh: '虚构自由' },
    jointTitle: { en: 'Made-up joint', zh: '虚构铰' },
    heldAtTitle: { en: 'Made-up held at', zh: '虚构挂在' },
    jointKinds: ['kind_hinge', 'kind_weld'],
    bodyEndProperty: 'end_child',
    otherEndProperty: 'end_parent',
    framesItCanBeHeldAt: [],
    freeOnlyProperties: ['offset_quantity', 'turn_quantity'],
  });
  assert.deepEqual(
    kinds.filter((kind) => kind.attachment === null).map((kind) => kind.kind),
    described.map((kind) => kind.kind).filter((kind) => kind !== 'kind_body'),
  );
  const body = described.find((kind) => kind.kind === 'kind_body')!;
  for (const missing of ['joint_kinds', 'joint_title', 'held_at_title']) {
    assert.throws(() => readElementKinds({ element_kinds: [{ ...body, attachment: without(body.attachment!, missing) }] }), new RegExp(`${missing} is missing`));
  }
  assert.throws(() => readElementKinds({ element_kinds: [{ kind: 'kind_a', title: { en: 'A', zh: '甲' }, properties: [] }] }), /attachment is missing/);
  assert.throws(() => readElementKinds({ element_kinds: [{ kind: 'kind_a', title: { en: 'A', zh: '甲' }, attachment: null }] }), /properties is missing/);
  assert.throws(() => readElementKinds({ element_kinds: [{ kind: 'kind_a', properties: [], attachment: null }] }), /title is missing/);
  assert.throws(() => readElementKinds({ element_kinds: [{ kind: 'kind_a', title: { en: 'A' }, properties: [], attachment: null }] }), /zh is missing/);
});

test('a body’s properties come with its attachment, every other subject’s with none', () => {
  const frame = { kind: 'kind_frame', name: 'frame_a' };
  const attachment = {
    summary: { en: 'Hanging', zh: '挂着' },
    note: null,
    joint: { kind: 'kind_hinge', name: 'hinge_b' },
    held_at: origin,
    can_become_free: true,
    can_take_joint: true,
    frames_on_body: [{ kind: 'kind_body', name: 'body_b' }],
    frames_it_can_be_held_at: [{ kind: 'kind_body', name: 'body_a' }, frame],
  };
  assert.deepEqual(readAttachment({ properties: [], attachment }), {
    summary: { en: 'Hanging', zh: '挂着' },
    note: null,
    joint: { kind: 'kind_hinge', name: 'hinge_b' },
    heldAt: origin,
    canBecomeFree: true,
    canTakeJoint: true,
    framesOnBody: [{ kind: 'kind_body', name: 'body_b' }],
    framesItCanBeHeldAt: [{ kind: 'kind_body', name: 'body_a' }, frame],
  });
  assert.deepEqual(readAttachment({ properties: [], attachment: { ...attachment, joint: null, held_at: null, note: { en: 'A note', zh: '注' } } })?.note, { en: 'A note', zh: '注' });
  assert.throws(() => readAttachment({ properties: [], attachment: without(attachment, 'held_at') }), /held_at is missing/);
  assert.equal(readAttachment({ properties: [], attachment: null }), null);
  assert.throws(() => readAttachment({ properties: [] }), /attachment is missing/);
  assert.throws(() => readAttachment({ properties: [], attachment: without(attachment, 'can_take_joint') }), /can_take_joint is missing/);
  assert.throws(() => readAttachment({ properties: [], attachment: { ...attachment, frames_on_body: [{ kind: 'kind_body' }] } }), /name is missing/);
});

test('the model tree is read row by row: titles, subjects, notes, what each row creates, and the rows under it', () => {
  const [domain] = readModelTree({
    nodes: [
      {
        key: 'a domain',
        title: { en: 'A domain', zh: '一个域' },
        subject: null,
        provided: true,
        note: { en: 'A note', zh: '注' },
        creates: [{ kind: 'kind_a', fixed_properties: {} }],
        actions: [], attaches: [],
        children: [
          {
            key: 'an element',
            title: null,
            subject: { element: { kind: 'kind_a', name: 'a' } },
            provided: true,
            note: null,
            creates: [{ kind: 'kind_b', fixed_properties: { owner_ref: 'a' } }],
            actions: [], attaches: [],
            children: [],
          },
          { key: 'settings', title: { en: 'Settings', zh: '设置' }, subject: { settings: 'made_up_word' }, provided: true, note: null, creates: [], actions: [], attaches: [], children: [] },
          { key: 'later', title: { en: 'Later', zh: '以后' }, subject: null, provided: false, note: { en: 'Comes later.', zh: '以后提供。' }, creates: [], actions: [], attaches: [], children: [] },
          { key: 'links', title: { en: 'Links', zh: '连接' }, subject: null, provided: true, note: null, creates: [], actions: [], attaches: [{ kind: 'kind_a', name: 'a' }], children: [] },
        ],
      },
    ],
  });
  assert.deepEqual(domain, {
    key: 'a domain',
    title: { en: 'A domain', zh: '一个域' },
    subject: null,
    provided: true,
    note: { en: 'A note', zh: '注' },
    creates: [{ kind: 'kind_a', fixedProperties: {} }],
    actions: [], attaches: [],
    children: [
      {
        key: 'an element',
        title: null,
        subject: { element: { kind: 'kind_a', name: 'a' } },
        provided: true,
        note: null,
        creates: [{ kind: 'kind_b', fixedProperties: { owner_ref: 'a' } }],
        actions: [], attaches: [],
        children: [],
      },
      { key: 'settings', title: { en: 'Settings', zh: '设置' }, subject: { settings: 'made_up_word' }, provided: true, note: null, creates: [], actions: [], attaches: [], children: [] },
      { key: 'later', title: { en: 'Later', zh: '以后' }, subject: null, provided: false, note: { en: 'Comes later.', zh: '以后提供。' }, creates: [], actions: [], attaches: [], children: [] },
      { key: 'links', title: { en: 'Links', zh: '连接' }, subject: null, provided: true, note: null, creates: [], actions: [], attaches: [{ kind: 'kind_a', name: 'a' }], children: [] },
    ],
  });
  const row = { key: 'k', title: null, subject: null, provided: true, note: null, creates: [], actions: [], attaches: [], children: [] };
  assert.throws(() => readModelTree({ nodes: [without(row, 'children')] }), /k.children is missing/);
  assert.throws(() => readModelTree({ nodes: [without(row, 'provided')] }), /k.provided is missing/);
  assert.throws(() => readModelTree({ nodes: [{ ...row, subject: { neither: 1 } }] }), /settings is missing/);
  assert.throws(() => readModelTree({ nodes: [{ ...row, creates: [{ kind: 'kind_a' }] }] }), /fixed_properties is missing/);
  assert.throws(() => readModelTree({ nodes: [without(row, 'attaches')] }), /k.attaches is missing/);
  assert.throws(() => readModelTree({ nodes: [without(row, 'actions')] }), /k.actions is missing/);
  const title = { en: 'Fixture', zh: '示例' };
  const choice = { command: 'set_fixture', parameter: 'file', title, options: [{ label: 'Example', value: 'example.json' }] };
  const upload = { command: 'load_fixture', title, note: null, fields: [{ name: 'file', title, kind: 'file', required: true, accept: '.json', options: [] }], keeps: [], previews: false };
  const bare = { command: 'work_out_fixture', title, note: title, fields: [], keeps: ['part_a (Z)', 'part_b (X, Y)'], previews: false };
  const amount = { name: 'amount', title, kind: 'number', required: true, accept: '', options: [] };
  const parts = { name: 'parts', title, kind: 'choices', required: false, accept: '', options: [{ label: 'Part A', value: 'part_a' }] };
  const previewed = { ...bare, fields: [parts], previews: true };
  const readActions = (...actions: unknown[]) => readModelTree({ nodes: [{ ...row, subject: { settings: 'made_up_word' }, actions }] })[0]!.actions;
  assert.deepEqual(readActions(choice, upload, bare, { ...bare, fields: [amount] }, previewed), [choice, upload, bare, { ...bare, fields: [amount] }, previewed]);
  assert.throws(() => readActions({ ...bare, fields: [without(parts, 'options')] }), /parts.options is missing/);
  assert.throws(() => readActions(without(bare, 'previews')), /work_out_fixture.previews is missing/);
  assert.throws(() => readActions(without(choice, 'options')), /set_fixture.options is missing/);
  assert.throws(() => readActions({ ...choice, title: { en: 'Fixture' } }), /title.zh is missing/);
  assert.throws(() => readActions({ ...choice, options: [{ label: 'Example' }] }), /value is missing/);
  assert.throws(() => readActions({ ...upload, fields: [without(upload.fields[0]!, 'required')] }), /file.required is missing/);
  assert.throws(() => readActions({ ...bare, fields: [{ ...amount, kind: 'colour' }] }), /unknown form field kind for 'amount'/);
  assert.throws(() => readActions(without(bare, 'note')), /work_out_fixture.note is missing/);
  assert.throws(() => readActions(without(bare, 'keeps')), /work_out_fixture.keeps is missing/);
});

test('a creation names the element it made, an edit the subject it leaves, and a removal everything it takes', () => {
  assert.deepEqual(readCreatedElement({ element: { kind: 'kind_a', name: 'made' } }), { kind: 'kind_a', name: 'made' });
  assert.throws(() => readCreatedElement({}), /element is missing/);
  assert.deepEqual(readEditedSubject({ subject: { element: { kind: 'kind_a', name: 'renamed' } } }), { element: { kind: 'kind_a', name: 'renamed' } });
  assert.deepEqual(readEditedSubject({ subject: { settings: 'made_up_word' } }), { settings: 'made_up_word' });
  assert.throws(() => readEditedSubject({ element: { kind: 'kind_a', name: 'renamed' } }), /subject is missing/);
  assert.deepEqual(
    readRemovedElements({
      removed_elements: [
        { kind: 'kind_a', name: 'a' },
        { kind: 'kind_b', name: 'b' },
      ],
    }),
    [
      { kind: 'kind_a', name: 'a' },
      { kind: 'kind_b', name: 'b' },
    ],
  );
  assert.throws(() => readRemovedElements({}), /removed_elements is missing/);
});

test('every drawing of a preview names its element', () => {
  const vehicle = fakeVehicle();
  assert.equal(readPreview({ preview: null }), null);
  const drawing = { ...vehicle.drawings, project_revision: 7, grid_frame: null, path_frames: [], path_extension_lengths_meters: [0, 0], section_frames: [], swept_sections: [] };
  const preview = readPreview({ preview: drawing })!;
  assert.equal(preview.projectRevision, 7);
  assert.deepEqual(
    preview.rigidBodies.map((body) => body.element),
    ['body_a', 'body_b', 'body_c'].map((name) => ({ kind: 'kind_body', name })),
  );
  assert.deepEqual(preview.forceElements[0]?.element, { kind: 'kind_spring', name: 'spring_a' });
  assert.deepEqual(
    preview.wheels.map((wheel) => [wheel.element.name, wheel.wheelBody.name, wheel.outwardSpinAxisInDrawingFrame[1]]),
    [
      ['body_b.left', 'body_b', -1],
      ['body_b.right', 'body_b', 1],
    ],
  );
  const { nominal_rolling_radius_meters: __, ...withoutRadius } = (vehicle.drawings['wheels'] as Record<string, unknown>[])[0]!;
  assert.throws(() => readPreview({ preview: { ...drawing, wheels: [withoutRadius] } }), /nominal_rolling_radius_meters is missing/);
  const unnamed = { body_name: 'body_a', rotation_drawing_from_body: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], origin_in_drawing_frame_meters: [0, 0, 0] };
  assert.throws(() => readPreview({ preview: { ...drawing, rigid_bodies: [unnamed] } }), /element is missing/);
  assert.throws(() => readPreview({ preview: { ...drawing, weld_joints: undefined } }), /weld_joints/);
});

test('indexed tables decode their own columns, row addresses and choices', () => {
  const title = { en: 'Mode', zh: '模式' };
  const sequence = { group: 'example', table: 'modes', index: null };
  const subject = { sequence: { ...sequence, index: 0 } };
  const column = { name: 'mode', value_kind: 'token', title, editable: true, section: null, unit: '',
    choices: ['one'], choice_titles: { one: title } };
  const data = { subject: { sequence }, title, columns: [column], rows: [{ subject, label: 'A', cells: ['one'] }],
    insert_choices: [{ value: 'one', title }] };
  assert.deepEqual(readSequenceTable({ sequence_table: data }).rows, [{ subject, label: 'A', cells: [title] }]);
  assert.throws(() => readSequenceTable({ sequence_table: { ...data, rows: [{ subject: { sequence }, cells: ['one'] }] } }), /row subject/);
  assert.throws(() => readSequenceTable({ sequence_table: { ...data, columns: [without(column, 'unit')] } }), /unit/);
});

test('a time preview keeps the original nodes and the separate one-sided derivative segments', () => {
  const plot = { values: [[0, 2], [1, 3]], nodes: [[0, 2]],
    derivative_segments: [[[-1, 0], [0, 0]], [[0, 1], [1, 1]]], derivative_endpoints: [[0, 1]] };
  assert.deepEqual(readTimeCurvePlot(plot), {
    values: plot.values, nodes: plot.nodes, derivativeSegments: plot.derivative_segments,
    derivativeEndpoints: plot.derivative_endpoints,
  });
  assert.throws(() => readTimeCurvePlot({ ...plot, values: [[0, null]] }), /time curve/);
});

test('numeric plots carry axes and finite coordinate pairs for their stated range', () => {
  const title = { en: 'Length', zh: '长度' };
  const axis = { title, value_kind: 'number', unit: 'm' };
  const data = { horizontal: axis, vertical: axis, parameter: axis, equal_scale: true, note: null, range: [2, 6],
    curves: [{ title, points: [[2, 3], [6, 4]] }] };
  assert.deepEqual(readSequencePlot({ plot: data })?.curves, data.curves);
  assert.equal(readSequencePlot({ plot: null }), null);
  assert.throws(() => readSequencePlot({ plot: { ...data, curves: [{ title, points: [[2, 3], [6, null]] }] } }), /coordinates/);
});

test('time inputs keep the stated curve and use only the methods named by the service', () => {
  const field = { name: 'level', title, value_kind: 'time_value', editable: true, section: null,
    choices: ['left', 'right'], choice_titles: sideTitles, time_title: title, constant_title: title,
    derivative_title: sideTitles.right };
  const read = (value: unknown) => readProperties({ properties: [{ ...field, value }] })[0]!;
  const table = { interpolation: 'left', points: [{ time_seconds: 0.10000000025, value: 1 }] };
  const property = read(table);
  assert.ok(property.valueKind === 'time_value');
  assert.deepEqual(property.derivativeTitle, sideTitles.right);
  assert.deepEqual(property.value, table); // An incomplete table is still available for repair.
  assert.equal(read(0).value, 0);
  assert.throws(() => read({ ...table, interpolation: 'other' }));
  assert.throws(() => read({ constant_value: 2 }));
});
