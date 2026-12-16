// Drives the real modelling service through the modelling server the way the
// interface does, with the interface's own session, readers and drawing, and
// asserts the structure of what comes back, never its numbers. For each
// reference vehicle: open, outline, the properties of every element, the
// drawing with one wheel per contact interface and the visual definition from
// the service, an edit the check passes, an edit the check refuses, undo and
// redo. On GZ18, structural editing: a body, a frame on it and a force element
// from that frame to one the vehicle had are created; the body is renamed and
// the frame follows; removing the body takes the frame and the force element
// with it; undoing everything gives back the outline the vehicle opened with.
// Then a vehicle whose contact record does not fit it: it opens, its check
// refuses it, there is no drawing, and its outline and properties read. The
// model tree holds every element of each outline once; a frame is created
// through the offer of a body's row and stands under that body, also after the
// body is renamed; on GZ18 every editable number of the tree's settings is
// set, read back and undone, the wheels are drawn anew at a new nominal
// rolling radius, and a read-only property is refused. On GZ18 and IRW every
// rigid body is read with its attachment and nothing else is; no body is
// special: every one that moves freely can take a joint and has nothing the
// matter, and every one can be removed; the row of the joints attaches the
// bodies that can take one and creates nothing. On GZ18 a body created with a
// joint hangs on it, and one created free that takes a joint and becomes free
// again reads free. On GZ18 and IRW every rotation is read with its matrix
// and the three angles in radians that give it; on GZ18 a marker's
// orientation and a free body's placement are set by three angles, read back
// with them and drawn turned, and undone to what the record held; a marker is
// created with its orientation. Last, saving, in a temporary folder of
// projects removed at the end: GZ18 edited,
// saved as a project, with no undo step, the folder listed, IRW opened, the
// project opened again with its outline and the edited value as they were;
// unsaved changes through an edit and its undo, Save, and a name the service
// refuses; get_session at each stage. The single rigid body starts a new
// project from its template: one free rigid body, no contact record, a check
// that passes, no project file, and a drawing of its part without a wheel
// section; a template that cannot be read is refused.
// The starting points are this app's catalogue; the vehicle that does not fit
// has an interface naming a missing body. Kinds are
// told apart by the preview's drawings and properties by their descriptions:
// no kind and no property is named here.
// Exits non-zero at the first broken expectation.
//
// Usage: npm run check-service -- <service binary> <repository root> <job command> [result command]
// Runs jobs and reads their curves and scenes over HTTP. The reader defaults to orvd_read_simulation_results on PATH.

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { copyFile, cp, mkdir, mkdtemp, readFile, readdir, rename, rm, symlink, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { basename, join, resolve } from 'node:path';
import { setInterval } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';

import { readProjectStartingPointCatalogue, type ProjectStartingPointCatalogueEntry } from '../server/read_project_starting_point_catalogue.ts';
import { startVehicleModelingHttpServer } from '../server/vehicle_modeling_http_server.ts';
import { createModelPalette } from '../src/scene/vehicle_model_view_colors_and_materials.ts';
import { assignPartsToDrawnBodies, VehiclePreviewScene } from '../src/scene/vehicle_preview_scene.ts';
import { fetchProjectStartingPoints, type ProjectStartingPoint } from '../src/service/fetch_project_starting_points.ts';
import { fetchVehicleProjectsDirectory } from '../src/service/fetch_vehicle_projects_directory.ts';
import { rowPathOfSubject } from '../src/service/find_model_tree_rows.ts';
import { modelingServerCommandChannel, type SendCommand } from '../src/service/modeling_server_command_channel.ts';
import type { ProjectJob } from '../src/service/project_job.ts';
import type { RecordedScene } from '../src/service/recorded_scene.ts';
import {
  type DefinitionChoices,
  elementKey,
  readCheckReport,
  readProperties,
  readServiceSessionDescription,
  rotationByAngles,
  sameElement,
  sameSubject,
  subjectElement,
  type Attachment,
  type AttachmentSetting,
  type ElementReference,
  type ModelTreeNode,
  type PropertyDescription,
  type PropertyReading,
  type RotationReading,
  type ServiceSessionDescription,
  type Vector3,
} from '../src/service/vehicle_modeling_service_protocol.ts';
import { checkStatus, VehicleEditingSession, previewIsStale, type OpenChoice, type SessionState } from '../src/session/vehicle_editing_session.ts';
import type { ReferenceDescription } from '../src/ui/element_reference_picker_rules.ts';

const [servicePath, repositoryRoot, jobCommand, resultCommand] = process.argv.slice(2);
if (servicePath === undefined || repositoryRoot === undefined || jobCommand === undefined) {
  throw new Error('usage: npm run check-service -- <service binary> <repository root> <job command> [result command]');
}

const library = (folder: string, ...path: string[]): string => resolve(join(repositoryRoot, 'vehicle_library', folder, ...path));

async function vehicleWithMissingWheel(directory: string, source: ProjectStartingPointCatalogueEntry): Promise<ProjectStartingPointCatalogueEntry> {
  const contact = JSON.parse(await readFile(library('irw', 'contact_record.json'), 'utf8'));
  contact.declaration.interfaces[0].wheel_body_name = 'missing_wheel_body';
  const contactPath = join(directory, 'contact_with_missing_wheel.json');
  await writeFile(contactPath, JSON.stringify(contact));
  const document = JSON.parse(await readFile(library('irw', 'subsystem.json'), 'utf8'));
  const model = document.model;
  model.vehicle_definition.file = library('irw', model.vehicle_definition.file);
  model.initial_state.from_resolved_startup.file = library('irw', model.initial_state.from_resolved_startup.file);
  model.wheel_rail_contact_declaration.from_contact_record.file = contactPath;
  model.visual_definition = null;
  const file = join(directory, 'missing_wheel.json');
  await writeFile(file, JSON.stringify(document));
  return {
    name: 'IRW_WITH_MISSING_WHEEL',
    title: { en: 'IRW with a missing wheel', zh: '车轮缺失的 IRW' },
    description: { en: 'A wheel interface names a missing body.', zh: '车轮接口引用的刚体缺失。' },
    category: { en: 'Checks', zh: '检查' },
    open: { ...source.open, arguments: { ...source.open.arguments, file } },
  };
}

function startingAt(startingPoint: ProjectStartingPoint): OpenChoice {
  return { source: 'starting_point', startingPoint };
}

function fail(message: string): never {
  throw new Error(message);
}

function checkReasons(state: SessionState): string {
  return state.check?.report.refusals.map((refusal) => refusal.message).join('; ') ?? '';
}

/** The session's state once the action is done, with nothing refused and nothing failed. */
async function settled(session: VehicleEditingSession, action: Promise<unknown>): Promise<SessionState> {
  await action;
  const state = session.state;
  if (state.failure !== null) fail(`the session failed: ${state.failure}`);
  if (state.commandRefusal !== null) fail(`the service refused: ${state.commandRefusal.message}`);
  return state;
}

/** The editable number properties of every element, in outline order, with their values. */
async function editableNumbers(session: VehicleEditingSession, elements: ElementReference[]): Promise<{ element: ElementReference; property: PropertyReading & { valueKind: 'number' } }[]> {
  const found = [];
  for (const element of elements) {
    const state = await settled(session, session.select({ element: element }));
    for (const property of state.properties) {
      if (property.editable && property.valueKind === 'number') found.push({ element, property });
    }
  }
  return found;
}

/** Every row of the tree, at any depth, each after the rows above it. */
function treeRows(tree: readonly ModelTreeNode[]): ModelTreeNode[] {
  return tree.flatMap((row) => [row, ...treeRows(row.children)]);
}

function sessionAt(origin: string): VehicleEditingSession {
  return new VehicleEditingSession(modelingServerCommandChannel(origin));
}

/**
 * Reads the properties of every element: each has some, all in value kinds the
 * interface shows. A value the element does not hold is never editable, apart
 * from an optional reference that names none, which is. The rotations held are
 * counted, and those read with both their matrix and their angles.
 */
async function readEveryElement(
  session: VehicleEditingSession,
  elements: ElementReference[],
): Promise<{ properties: number; absent: number; namingNone: number; rotations: number; rotationsWithBothParts: number }> {
  const counts = { properties: 0, absent: 0, namingNone: 0, rotations: 0, rotationsWithBothParts: 0 };
  for (const element of elements) {
    const state = await settled(session, session.select({ element: element }));
    assert.ok(state.properties.length > 0, `${element.kind} ${element.name} has no properties`);
    for (const property of state.properties) {
      if (property.valueKind === 'rotation' && property.value !== null) {
        counts.rotations += 1;
        if (property.value.matrixRows !== null && property.value.rollPitchYawRadians !== null) counts.rotationsWithBothParts += 1;
      }
      if (property.value !== null) continue;
      if (property.valueKind === 'element_reference' && property.optional) {
        assert.equal(property.editable, true, `${element.name}.${property.name} names none and cannot be set`);
        counts.namingNone += 1;
      } else {
        assert.equal(property.editable, false, `${element.name}.${property.name} holds no value but is editable`);
        counts.absent += 1;
      }
    }
    counts.properties += state.properties.length;
  }
  return counts;
}

async function checkVehicle(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  let state = await settled(session, session.open(startingAt(vehicle)));
  const outline = state.outline ?? fail('no outline after opening');
  assert.ok(outline.vehicleName.length > 0);
  assert.equal(state.revision, 0);
  assert.equal(state.hasUnsavedChanges, false);
  // The visual definition comes from the service, and the interface can draw from it.
  assert.ok(state.visualGeometry?.parts.length, `${vehicle.name} opens without drawable geometry`);
  assert.deepEqual(state.visualGeometry.problems, []);
  assert.equal(checkStatus(state), 'passed', `${vehicle.name} does not pass its check when opened: ${checkReasons(state)}`);
  const kinds = [...new Set(outline.elements.map((element) => element.kind))];
  // The outline lists the elements kind by kind: each kind is one run.
  assert.equal(kinds.length, outline.elements.filter((element, index) => outline.elements[index - 1]?.kind !== element.kind).length);
  // The model tree holds every element of the outline exactly once, whatever it nests under what.
  const rows = treeRows(state.modelTree ?? fail('no model tree after opening'));
  const rowsWithActions = rows.filter((row) => row.actions.length > 0);
  assert.ok(rowsWithActions.some((row) => row.subject && 'settings' in row.subject), `${vehicle.name} offers no settings actions`);
  for (const row of rowsWithActions) {
    assert.ok(row.subject && ('settings' in row.subject || 'element' in row.subject));
    for (const action of row.actions) {
      assert.ok(action.command && action.title.en && action.title.zh);
      if ('fields' in action) {
        assert.ok(action.fields.every(({ name, title }) => name && title.en && title.zh));
        assert.ok(action.note === null || (action.note.en && action.note.zh));
      } else {
        assert.ok(action.parameter && action.options.length && action.options.every(({ label, value }) => label && value));
      }
    }
  }
  const inTree = rows.flatMap((row) => {
    const element = subjectElement(row.subject);
    return element === null ? [] : [elementKey(element)];
  });
  const worldOrigin = elementKey({ kind: 'fixed_frame', name: 'world' });
  assert.deepEqual(inTree.sort(), [...outline.elements.map(elementKey), worldOrigin].sort(),
    `${vehicle.name}'s tree must contain the world origin and each declared element once`);
  const firstLevel = (state.modelTree ?? []).length;
  // The interface does not read contact_record_present; it is reported to tell which service was checked.
  const rawOutline = await (await fetch(`${origin}/api/command`, { method: 'POST', body: JSON.stringify({ id: 0, command: 'get_outline' }) })).json();

  const read = await readEveryElement(session, outline.elements);
  state = session.state;
  assert.ok(read.rotations > 0, `${vehicle.name} holds no rotation`);
  assert.equal(read.rotationsWithBothParts, read.rotations, `of ${vehicle.name}'s rotations only ${read.rotationsWithBothParts} of ${read.rotations} read with their matrix and angles`);

  // The drawing: every drawing shows one outline element and no element is drawn twice; the visual parts all find their body.
  const preview = state.preview ?? fail('no preview after a passed check');
  assert.equal(preview.projectRevision, state.revision);
  const drawn = new VehiclePreviewScene(preview, state.visualGeometry, createModelPalette());
  const outlineKeys = new Set(outline.elements.map(elementKey));
  const drawnKeys = drawn.drawings.map((drawing) => elementKey(drawing.element));
  assert.ok(drawnKeys.length > 0 && drawnKeys.every((key) => outlineKeys.has(key)));
  assert.equal(new Set(drawnKeys).size, drawnKeys.length);
  assert.deepEqual(assignPartsToDrawnBodies(state.visualGeometry, preview).withoutBody, []);
  const sharedNames = drawn.drawings.filter((drawing) =>
    outline.elements.some((element) => element.name === drawing.element.name && element.kind !== drawing.element.kind),
  ).length;

  // The wheels: a wheel names its contact interface, so the contact interfaces are the outline's elements of the
  // wheels' kind. There is one wheel per contact interface, and every wheel turns with a drawn rigid body.
  const wheelElements = preview.wheels.map((wheel) => elementKey(wheel.element));
  assert.ok(wheelElements.length > 0, `${vehicle.name} is drawn without wheels`);
  const contactInterfaceKind = preview.wheels[0]!.element.kind;
  const contactInterfaces = outline.elements.filter((element) => element.kind === contactInterfaceKind).map(elementKey);
  assert.deepEqual([...wheelElements].sort(), [...contactInterfaces].sort(), 'the wheels are not one per contact interface of the outline');
  const drawnBodies = new Set(preview.rigidBodies.map((body) => elementKey(body.element)));
  const wheelBodies = new Set(preview.wheels.map((wheel) => elementKey(wheel.wheelBody)));
  for (const body of wheelBodies) assert.ok(drawnBodies.has(body), `the wheel body ${body} is not a drawn rigid body`);

  // An edit: twice an editable positive number, read back as sent and checked; the check passes it and draws it.
  const numbers = await editableNumbers(session, outline.elements.filter((element, index) => outline.elements.findIndex((other) => other.kind === element.kind) === index));
  const edited = numbers.find((entry) => entry.property.value! > 0) ?? fail('no editable positive number');
  const doubled = 2 * edited.property.value!;
  await settled(session, session.select({ element: edited.element }));
  assert.equal(await session.setProperty({ element: edited.element }, edited.property.name, doubled), true);
  state = session.state;
  assert.equal(state.revision, 1);
  assert.equal(state.canUndo, true);
  assert.equal(state.properties.find((property) => property.name === edited.property.name)?.value, doubled);
  assert.equal(checkStatus(state), 'passed', `doubling ${edited.property.name} was refused: ${checkReasons(state)}`);
  assert.equal(state.preview?.projectRevision, state.revision);

  // An edit the check refuses: the negative of an editable positive number, until one is refused.
  let refused: SessionState | null = null;
  for (const entry of numbers.filter((candidate) => candidate.property.value! > 0)) {
    await settled(session, session.select({ element: entry.element }));
    assert.equal(await session.setProperty({ element: entry.element }, entry.property.name, -entry.property.value!), true);
    if (checkStatus(session.state) === 'failed') {
      refused = session.state;
      assert.equal(refused.check!.report.refusals[0]?.property, entry.property.name);
      break;
    }
    await settled(session, session.undo());
  }
  refused ??= fail('no negated number made the check refuse');
  const [refusal] = refused.check!.report.refusals;
  assert.deepEqual(refusal?.subject, refused.selection);
  assert.ok(refusal.message.length > 0);
  assert.ok(previewIsStale(refused), 'a refused check keeps the older drawing');

  // Undo brings back a project the check passes, and a drawing of it; redo steps forward again.
  state = await settled(session, session.undo());
  assert.equal(state.canRedo, true);
  assert.equal(checkStatus(state), 'passed');
  assert.equal(state.preview?.projectRevision, state.revision);
  const beforeRedo = state.revision;
  state = await settled(session, session.redo());
  assert.equal(state.revision, beforeRedo + 1);
  assert.equal(checkStatus(state), 'failed');

  return [
    `${vehicle.name}: ${outline.elements.length} elements in ${kinds.length} kinds, each once in a model tree of ${firstLevel} first-level rows and ${inTree.length} element rows,`,
    `  ${read.properties} properties read, ${read.absent} without a value and none of those editable,`,
    `  ${read.rotations} rotations held, each read with its matrix and the three angles in radians that give it,`,
    `  ${read.namingNone} optional references naming none, each of them editable,`,
    `  contact_record_present ${String(rawOutline.result.contact_record_present)},`,
    `  ${drawn.drawings.length} drawings, each of its own element; ${sharedNames} of them share their name with an element of another kind,`,
    `  ${wheelElements.length} wheels, one per contact interface, turning with ${wheelBodies.size} drawn rigid bodies,`,
    `  check passed on open, refused '${refusal.message}', revision ${state.revision} after undo and redo`,
  ].join('\n');
}

/** A name no element of the outline has. */
function unusedName(elements: readonly ElementReference[], stem: string): string {
  let name = stem;
  for (let count = 2; elements.some((element) => element.name === name); count += 1) name = `${stem}_${count}`;
  return name;
}

/**
 * Structural editing through the interface's session. The kinds come from
 * the preview's lists, a body's, a frame's and a force element's, and every
 * property sent is found by its description: the name by its value kind, the
 * references a new element must give by being required.
 */
async function checkStructuralEditing(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  let state = await settled(session, session.open(startingAt(vehicle)));
  const opened = state.outline ?? fail('no outline after opening');
  const preview = state.preview ?? fail('no preview after opening');
  const bodyKind = (preview.rigidBodies[0] ?? fail('nothing drawn as a rigid body')).element.kind;
  const frameKind = (preview.fixedFrames[0] ?? fail('nothing drawn as a fixed frame')).element.kind;
  const forceKind = (preview.forceElements[0] ?? fail('nothing drawn as a force element')).element.kind;
  const properties = (kind: string): PropertyDescription[] => (state.elementKinds.find((each) => each.kind === kind) ?? fail(`'${kind}' is not described`)).properties;
  const requiredReferences = (kind: string): ReferenceDescription[] =>
    properties(kind).filter((property): property is ReferenceDescription => property.valueKind === 'element_reference' && !property.optional);
  const created = async (kind: string, stem: string, given: Record<string, unknown>, attachment: AttachmentSetting | null = null): Promise<ElementReference> => {
    const name = unusedName(opened.elements, stem);
    const refusal = await session.createElement(kind, name, given as Record<string, string>, attachment);
    assert.equal(refusal, null, `creating a ${kind} was refused: ${refusal?.message}`);
    const element = { kind, name };
    assert.deepEqual(session.state.selection, { element }, 'a created element is selected');
    return element;
  };
  /** Whether the element's row stands under the owner's row in the model tree. */
  const under = (element: ElementReference, owner: ElementReference): boolean =>
    (rowPathOfSubject(session.state.modelTree!, { element }) ?? []).some((row) => sameSubject(row.subject, { element: owner }));

  // A body, given nothing but its name and that it moves freely: the service's defaults stand for the rest.
  const body = await created(bodyKind, 'structural_check_body', {}, { free: true });
  // A frame on it, made through the offer of a row under the body's own row, which fixes what puts it on the body.
  const frameReferences = requiredReferences(frameKind);
  assert.ok(frameReferences.length > 0 && frameReferences.every((reference) => reference.referencedKinds.includes(bodyKind)));
  const bodyRow = rowPathOfSubject(session.state.modelTree!, { element: body })?.at(-1) ?? fail('the new body has no row in the model tree');
  const offering = treeRows(bodyRow.children).find((row) => row.creates.some((offer) => offer.kind === frameKind)) ?? fail('no row under the new body offers a frame');
  await settled(session, session.startCreation(offering));
  const frameOffer = session.state.creation?.chosen ?? fail('the row under the body offers more than a frame');
  assert.ok(Object.keys(frameOffer.fixedProperties).length > 0, 'the frame offered under the body fixes nothing');
  const frame = await created(frameKind, 'structural_check_frame', frameOffer.fixedProperties);
  assert.ok(under(frame, body), 'the frame made through the body\'s offer does not stand under the body');
  // A force element from that frame to a frame the vehicle had.
  const ends = requiredReferences(forceKind);
  assert.ok(ends.length >= 2 && ends.every((end) => end.referencedKinds.includes(frameKind)), 'a force element names the frames at its ends');
  const vehicleFrame = opened.elements.find((element) => element.kind === frameKind)!;
  const force = await created(forceKind, 'structural_check_force', Object.fromEntries(ends.map((end, index) => [end.name, index === 0 ? frame.name : vehicleFrame.name])));

  // Renaming the selected body: the selection and the frame on it follow.
  const nameProperty = properties(bodyKind).find((property) => property.valueKind === 'element_name') ?? fail('a body has no name to set');
  const renamed = { kind: bodyKind, name: unusedName(opened.elements, 'structural_check_body_renamed') };
  await settled(session, session.select({ element: body }));
  assert.equal(await session.setProperty({ element: body }, nameProperty.name, renamed.name), true, `the rename was refused: ${session.state.editRefusal?.message}`);
  assert.deepEqual(session.state.selection, { element: renamed });
  assert.ok(under(frame, renamed), 'the frame does not stand under the renamed body');
  state = await settled(session, session.select({ element: frame }));
  for (const reference of frameReferences) assert.equal(state.properties.find((property) => property.name === reference.name)?.value, renamed.name);

  // Removing the body takes the frame and the force element with it; it waits to be confirmed.
  await settled(session, session.select({ element: renamed }));
  state = await settled(session, session.requestRemoval({ element: renamed }));
  const pending = state.pendingRemoval ?? fail('removing the body would take nothing but the body');
  for (const goes of [renamed, frame, force]) assert.ok(pending.removedElements.some((each) => sameElement(each, goes)), `${goes.name} would not be removed with the body`);
  state = await settled(session, session.confirmRemoval());
  assert.deepEqual(state.removedElements, pending.removedElements);
  assert.ok(pending.removedElements.every((gone) => !state.outline!.elements.some((each) => sameElement(each, gone))));
  assert.equal(state.selection, null);

  // Five edits undone give back the vehicle as it was opened.
  for (let step = 0; step < 5; step += 1) state = await settled(session, session.undo());
  assert.equal(state.canUndo, false);
  assert.deepEqual(state.outline!.elements, opened.elements);

  return [
    `${vehicle.name} structural editing: created ${bodyKind} '${body.name}', ${frameKind} '${frame.name}' through the offer of '${offering.title?.en}' under it`,
    `  (fixing ${Object.keys(frameOffer.fixedProperties).join(', ')}), and ${forceKind} '${force.name}' from it to '${vehicleFrame.name}';`,
    `  renamed the body to '${renamed.name}' and the frame followed, still under it in the tree; removed it with ${pending.removedElements.length - 1} elements that referred to it,`,
    `  five undos gave back the outline of ${opened.elements.length} elements the vehicle opened with; check ${checkStatus(state)} at revision ${state.revision}`,
  ].join('\n');
}

/** Whether two triples of angles are the same but for rounding. */
function sameAngles(read: readonly number[] | null, sent: readonly number[]): boolean {
  return read !== null && read.every((angle, index) => Math.abs(angle - sent[index]!) < 1e-12);
}

/**
 * Orientations through the interface's session: a marker's and a free body's
 * placement are set by three angles in radians, read back with those angles
 * and a matrix, drawn turned, and undone to what the record held, bit for bit;
 * a marker is created with its orientation. The marker is the first frame
 * drawn and the body the first drawn body whose rotation can be set; each
 * rotation is found by its value kind.
 */
async function checkOrientationEditing(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  let state = await settled(session, session.open(startingAt(vehicle)));
  const opened = state.outline ?? fail('no outline after opening');
  const rotationOf = (properties: readonly PropertyReading[]): (PropertyReading & { valueKind: 'rotation' }) | undefined =>
    properties.find((property): property is PropertyReading & { valueKind: 'rotation' } => property.valueKind === 'rotation' && property.editable);
  const drawnRotation = (element: ElementReference): unknown =>
    [...session.state.preview!.fixedFrames, ...session.state.preview!.rigidBodies].find((drawing) => sameElement(drawing.element, element))?.rotationDrawingFromLocal;

  /** Sets the element's rotation by the angles, checks what is read back and drawn, and undoes it. */
  const turned = async (element: ElementReference, angles: Vector3): Promise<string> => {
    state = await settled(session, session.select({ element }));
    const held = rotationOf(state.properties) ?? fail(`${element.name} has no rotation that can be set`);
    const before = { value: held.value, drawn: drawnRotation(element) };
    assert.equal(await session.setProperty({ element }, held.name, rotationByAngles(angles)), true, `turning ${element.name} was refused: ${session.state.editRefusal?.message}`);
    state = session.state;
    const after = state.properties.find((property) => property.name === held.name)!.value as RotationReading;
    assert.ok(sameAngles(after.rollPitchYawRadians, angles), `${element.name}'s angles read back as ${String(after.rollPitchYawRadians)}`);
    assert.notEqual(after.matrixRows, null, `${element.name}'s rotation reads back without a matrix`);
    assert.equal(checkStatus(state), 'passed', `turning ${element.name} was refused by the check: ${checkReasons(state)}`);
    assert.equal(state.preview?.projectRevision, state.revision);
    assert.notDeepEqual(drawnRotation(element), before.drawn, `${element.name} is not drawn turned`);
    state = await settled(session, session.undo());
    assert.deepEqual(state.properties.find((property) => property.name === held.name)?.value, before.value, `undo does not give back ${element.name}'s rotation as the record held it`);
    assert.deepEqual(drawnRotation(element), before.drawn);
    return `${element.kind} '${element.name}' turned to (${angles.map((angle) => angle.toFixed(4)).join(', ')}) rad`;
  };

  const preview = state.preview ?? fail('no preview after opening');
  const marker = (preview.fixedFrames[0] ?? fail('nothing drawn as a fixed frame')).element;
  const markerTurned = await turned(marker, [Math.PI / 6, -Math.PI / 12, Math.PI / 2]);
  let freeBody: ElementReference | null = null;
  for (const drawing of preview.rigidBodies) {
    state = await settled(session, session.select({ element: drawing.element }));
    if (rotationOf(state.properties) !== undefined) {
      freeBody = drawing.element;
      break;
    }
  }
  const bodyTurned = await turned(freeBody ?? fail('no drawn body has an editable initial orientation'), [Math.PI / 60, 0, 0]);

  // A marker created with its orientation, through the offer of the first drawn body's row.
  const bodyRow = rowPathOfSubject(session.state.modelTree!, { element: preview.rigidBodies[0]!.element })?.at(-1) ?? fail('the first drawn body has no row');
  const offering = treeRows(bodyRow.children).find((row) => row.creates.some((offer) => offer.kind === marker.kind)) ?? fail('no row under the body offers a marker');
  await settled(session, session.startCreation(offering));
  const offer = session.state.creation?.chosen ?? fail('the row under the body offers more than a marker');
  const markerKind = state.elementKinds.find((kind) => kind.kind === marker.kind) ?? fail('the marker kind is not described');
  const rotationName = markerKind.properties.find((property) => property.valueKind === 'rotation' && property.editable)?.name ?? fail('a marker is created without its orientation');
  const createdMarker = { kind: marker.kind, name: unusedName(opened.elements, 'orientation_check_marker') };
  const createdAngles: Vector3 = [0, 0, Math.PI / 2];
  const refusal = await session.createElement(marker.kind, createdMarker.name, { ...(offer.fixedProperties as Record<string, string>), [rotationName]: rotationByAngles(createdAngles) }, null);
  assert.equal(refusal, null, `creating a marker with its orientation was refused: ${refusal?.message}`);
  state = session.state;
  assert.deepEqual(state.selection, { element: createdMarker });
  const createdRotation = state.properties.find((property) => property.name === rotationName)!.value as RotationReading;
  assert.ok(sameAngles(createdRotation.rollPitchYawRadians, createdAngles), `the new marker's angles read back as ${String(createdRotation.rollPitchYawRadians)}`);
  state = await settled(session, session.undo());
  assert.equal(state.canUndo, false);
  assert.deepEqual(state.outline!.elements, opened.elements);

  return [
    `${vehicle.name} orientations: ${markerTurned} and ${bodyTurned},`,
    `  each read back with those angles and a matrix, drawn turned, the check passing, and undone to the record as it was;`,
    `  ${marker.kind} '${createdMarker.name}' created with yaw ${createdAngles[2].toFixed(4)} rad read back with it, and undone`,
  ].join('\n');
}

/** Whether an attachment reads free: it hangs on no joint, cannot become free and can take a joint. */
function readsFree(attachment: Attachment | null): boolean {
  return attachment !== null && attachment.joint === null && !attachment.canBecomeFree && attachment.canTakeJoint;
}

/**
 * How a rigid body is attached, through the interface's session, structure
 * only. The properties of every element of the kind the service describes as
 * attached come with an attachment, and no other subject's do, settings
 * included. No body is special: every one that moves freely can take a joint
 * and has nothing the matter, and asking what removing any of them takes is
 * answered. The row listing the joints creates nothing and attaches every body
 * that moves freely and the unattached ones, and a joint kind is not created
 * alone. With the changes: a body created with a joint hangs on
 * it; a body created free takes a joint and becomes free again, and then reads
 * free, its joint gone; undoing the four edits gives back the outline the
 * vehicle opened with. The attached kind, the joint kinds and which property
 * names which end come from the service's description.
 */
async function checkAttachments(origin: string, vehicle: ProjectStartingPoint, withChanges: boolean): Promise<string> {
  const session = sessionAt(origin);
  let state = await settled(session, session.open(startingAt(vehicle)));
  const opened = state.outline ?? fail('no outline after opening');
  const attachedKind = state.elementKinds.find((kind) => kind.attachment !== null) ?? fail('no kind is described as attached');
  const description = attachedKind.attachment!;
  const attachments = new Map<string, Attachment>();
  for (const element of opened.elements) {
    state = await settled(session, session.select({ element }));
    if (element.kind === attachedKind.kind) attachments.set(elementKey(element), state.attachment ?? fail(`${element.name} is read without its attachment`));
    else assert.equal(state.attachment, null, `${element.kind} ${element.name} is read with an attachment`);
  }
  const settingsRows = treeRows(state.modelTree!).filter((row) => row.provided && row.subject !== null && 'settings' in row.subject);
  for (const row of settingsRows) {
    state = await settled(session, session.select(row.subject!));
    assert.equal(state.attachment, null, `the settings '${row.title?.en}' are read with an attachment`);
  }
  const read = [...attachments.values()];
  const hanging = read.filter((attachment) => attachment.joint !== null).length;
  const free = read.filter((attachment) => attachment.joint === null && !attachment.canBecomeFree).length;
  for (const [key, attachment] of attachments) {
    if (attachment.joint !== null || attachment.canBecomeFree) continue;
    // Moving freely: nothing keeps it so.
    assert.ok(attachment.canTakeJoint, `${key} moves freely and cannot take a joint`);
    assert.equal(attachment.note, null, `${key} moves freely, and its attachment says more: ${attachment.note?.en}`);
  }
  // Any of them can be removed: what removing it takes is answered, and nothing is removed until that is confirmed.
  for (const body of opened.elements.filter((element) => element.kind === attachedKind.kind)) {
    state = await settled(session, session.requestRemoval({ element: body }));
    const removal = state.pendingRemoval ?? fail(`removing ${body.name} is not asked about`);
    assert.ok(removal.removedElements.some((each) => sameElement(each, body)), `removing ${body.name} would not remove it`);
    state = await settled(session, session.cancelRemoval());
  }
  assert.deepEqual(state.outline!.elements, opened.elements);
  for (const attachment of read) {
    assert.equal(attachment.heldAt !== null, attachment.joint !== null, 'a body is held at a frame other than exactly when it hangs on a joint');
    if (attachment.joint === null) continue;
    assert.ok(opened.elements.some((element) => sameElement(element, attachment.joint)), `a body hangs on '${attachment.joint.name}', which the outline does not have`);
    assert.ok(description.jointKinds.includes(attachment.joint.kind), `a body hangs on a ${attachment.joint.kind}, which is no joint kind`);
    assert.ok(opened.elements.some((element) => sameElement(element, attachment.heldAt)), `a body is held at '${attachment.heldAt!.name}', which the outline does not have`);
  }

  // The row listing the joints creates nothing; its "+" attaches the free bodies that can take a joint and the unattached ones.
  const isJoint = (row: ModelTreeNode): boolean => {
    const element = subjectElement(row.subject);
    return element !== null && description.jointKinds.includes(element.kind);
  };
  const jointsRow = treeRows(state.modelTree!).find((row) => row.children.some(isJoint)) ?? fail('no row lists the joints');
  assert.equal(jointsRow.children.filter(isJoint).length, hanging, 'the joints are not as many as the bodies hanging on them');
  assert.deepEqual(jointsRow.creates, [], 'the joints row creates something');
  const attachable = opened.elements.filter((element) => {
    const attachment = attachments.get(elementKey(element));
    return attachment !== undefined && attachment.canTakeJoint && attachment.joint === null;
  });
  assert.deepEqual(jointsRow.attaches, attachable, 'the joints row attaches other bodies than the free ones and the unattached ones');
  const lines = [
    `${vehicle.name} attachments: ${attachments.size} ${attachedKind.kind} each read with its attachment, ${opened.elements.length - attachments.size} other elements and ${settingsRows.length} settings with none;`,
    `  ${hanging} hanging on a joint, each held at a frame of the outline, ${free} free, each able to take a joint with nothing the matter, ${attachments.size - hanging - free} neither;`,
    `  every one of the ${attachments.size} answered with what removing it takes;`,
    `  the row listing the ${hanging} joints creates nothing and attaches ${attachable.length}: ${attachable.map((element) => element.name).join(', ')}`,
  ];
  if (!withChanges) return lines.join('\n');

  // A joint is not created alone.
  const jointKind = description.jointKinds[0]!;
  const alone = await session.createElement(jointKind, unusedName(opened.elements, 'attachment_check_joint'), {}, null);
  assert.notEqual(alone, null, 'a joint was created alone');
  // A body created with a joint, held at a body that moves freely, hangs on it.
  const heldAt = opened.elements.find((element) => readsFree(attachments.get(elementKey(element)) ?? null)) ?? fail('no body reads free');
  const heldName = unusedName(opened.elements, 'attachment_check_held_body');
  const heldJoint = { kind: jointKind, name: unusedName(opened.elements, 'attachment_check_held_joint') };
  const heldRefusal = await session.createElement(attachedKind.kind, heldName, {}, { joint: { ...heldJoint, properties: { [description.otherEndProperty]: heldAt.name } } });
  assert.equal(heldRefusal, null, `creating a body with a joint was refused: ${heldRefusal?.message}`);
  assert.deepEqual(session.state.attachment?.joint, heldJoint, 'the body created with a joint does not hang on it');
  assert.deepEqual(session.state.attachment?.heldAt, heldAt, 'the body created with a joint is not held at the frame it was given');
  // A body created free takes a joint, and becomes free again: it reads free, its joint gone, and stays selected.
  const freeBody = { kind: attachedKind.kind, name: unusedName(opened.elements, 'attachment_check_free_body') };
  assert.equal(await session.createElement(freeBody.kind, freeBody.name, {}, { free: true }), null);
  assert.ok(readsFree(session.state.attachment), 'a body created free does not read free');
  await settled(session, session.startChangingAttachment());
  const takenJoint = { kind: jointKind, name: unusedName(opened.elements, 'attachment_check_taken_joint') };
  const taken = await session.setAttachment({ joint: { ...takenJoint, properties: { [description.bodyEndProperty]: freeBody.name, [description.otherEndProperty]: heldAt.name } } });
  assert.equal(taken, true, `taking a joint was refused: ${session.state.attachmentChange?.refusal?.message}`);
  assert.deepEqual([session.state.selection, session.state.attachment?.joint], [{ element: freeBody }, takenJoint]);
  await settled(session, session.startChangingAttachment());
  assert.equal(await session.setAttachment({ free: true }), true, `becoming free was refused: ${session.state.attachmentChange?.refusal?.message}`);
  assert.ok(readsFree(session.state.attachment), 'the body that took a joint and became free again does not read free');
  assert.ok(!session.state.outline!.elements.some((element) => sameElement(element, takenJoint)), 'the joint stays after the body became free');
  for (let step = 0; step < 4; step += 1) state = await settled(session, session.undo());
  assert.equal(state.canUndo, false);
  assert.deepEqual(state.outline!.elements, opened.elements);
  lines.push(
    `  a joint alone refused ('${alone?.message}'); '${heldName}' created hanging on ${jointKind} '${heldJoint.name}' held at '${heldAt.name}';`,
    `  '${freeBody.name}' created free, took ${jointKind} '${takenJoint.name}' and became free again, reading free with its joint gone; four undos gave back the outline`,
  );
  return lines.join('\n');
}

/**
 * The settings of the model tree through the interface's session: every
 * editable number of every settings row is set to another value, read back as
 * sent and undone, one step each; the one the drawing's wheels have as their
 * nominal rolling radius draws them anew at the new radius; a property the
 * service describes as read-only is refused, about its settings. Settings are
 * found as rows that select settings, and properties by their descriptions.
 */
async function checkSettings(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  let state = await settled(session, session.open(startingAt(vehicle)));
  const rows = treeRows(state.modelTree!).filter((row) => row.provided && row.subject !== null && 'settings' in row.subject);
  assert.ok(rows.length > 0, 'the model tree has no settings');
  const wheelRadius = (state.preview ?? fail('no drawing after opening')).wheels[0]?.nominalRollingRadiusMeters ?? fail('no wheel is drawn');
  const valueOf = (name: string): unknown => session.state.properties.find((property) => property.name === name)?.value;
  const edited: string[] = [];
  let wheelsRedrawnAt: number | null = null;
  let readOnly: { row: ModelTreeNode; property: string; value: unknown } | null = null;
  for (const row of rows) {
    state = await settled(session, session.select(row.subject));
    for (const property of state.properties) {
      if (!property.editable) {
        readOnly ??= { row, property: property.name, value: property.value };
        continue;
      }
      if (property.valueKind !== 'number') continue;
      const before = property.value;
      const changed = before === null || before === 0 ? 0.01 : before * 1.25;
      const revision = session.state.revision;
      assert.equal(await session.setProperty(row.subject!, property.name, changed), true, `${row.title?.en}: setting ${property.name} was refused: ${session.state.editRefusal?.message}`);
      assert.deepEqual([session.state.revision, valueOf(property.name)], [revision + 1, changed], `${row.title?.en}: ${property.name} did not read back as set`);
      if (before === wheelRadius) {
        const preview = session.state.preview ?? fail('no drawing after setting the radius');
        assert.equal(preview.projectRevision, session.state.revision, `the check refused a nominal rolling radius of ${changed}: ${checkReasons(session.state)}`);
        assert.ok(preview.wheels.every((wheel) => wheel.nominalRollingRadiusMeters === changed), 'the wheels are not drawn at the new radius');
        wheelsRedrawnAt = changed;
      }
      state = await settled(session, session.undo());
      assert.equal(valueOf(property.name), before, `${row.title?.en}: undo did not restore ${property.name}`);
      edited.push(`${row.title?.en} · ${property.name}`);
    }
  }
  assert.ok(edited.length > 0, 'no settings number can be set');
  assert.ok(wheelsRedrawnAt !== null, 'no settings number is the wheels\' nominal rolling radius in the drawing');
  const gravity = { settings: 'gravity' };
  state = await settled(session, session.select(gravity));
  assert.equal(await session.setProperty(gravity, state.properties[0]!.name, 0), true);
  const [gravityRefusal] = session.state.check!.report.refusals;
  assert.ok(gravityRefusal);
  assert.deepEqual([gravityRefusal.subject, gravityRefusal.property], [null, null]);
  assert.match(gravityRefusal.message, /magnitude must be finite and positive/);
  await settled(session, session.undo());
  const refusedOne = readOnly ?? fail('no settings property is read-only');
  const refused = await modelingServerCommandChannel(origin)('set_property', { subject: refusedOne.row.subject, property: refusedOne.property, value: refusedOne.value });
  if (refused.ok) fail(`${refusedOne.row.title?.en}: the read-only ${refusedOne.property} was set`);
  assert.ok(sameSubject(refused.refusal.subject, refusedOne.row.subject), 'the refusal is not about the settings');
  return [
    `${vehicle.name} settings: ${rows.length} settings rows (${rows.map((row) => row.title?.en).join(', ')});`,
    `  ${edited.length} editable numbers each set, read back and undone: ${edited.join(', ')};`,
    `  the wheels drawn anew at a nominal rolling radius of ${wheelsRedrawnAt} (from ${wheelRadius}); '${refusedOne.row.title?.en} · ${refusedOne.property}' refused as read-only:`,
    `  '${refused.refusal.message}'`,
  ].join('\n');
}

async function checkSequences(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  const opened = await settled(session, session.open(startingAt(vehicle)));
  const tables = treeRows(opened.modelTree!).flatMap(({ subject }) =>
    subject && 'sequence' in subject && subject.sequence.index === null ? [subject] : []);
  assert.ok(tables.length > 0);
  for (const subject of tables) {
    const state = await settled(session, session.select(subject));
    const table = state.sequenceTable ?? fail('the selected table has no description');
    const plot = await session.samplePlot({ sequence: table.location }, null, 16);
    assert.ok(plot?.curves.some((curve) => curve.points.length >= 16));
    if (!table.rows.length) continue;
    const added = await settled(session, session.editSequence(table.location, table.rows.length,
      { operation: 'insert', choice: table.choices[0]!.value }));
    assert.equal(added.sequenceTable?.rows.length, table.rows.length + 1);
    const undone = await settled(session, session.undo());
    assert.deepEqual(undone.sequenceTable?.rows, table.rows);
  }
  return `${vehicle.name}: ${tables.length} tables opened and plotted, populated tables edited and restored by undo.`;
}

async function checkNonFittingVehicle(origin: string, vehicle: ProjectStartingPoint): Promise<string> {
  const session = sessionAt(origin);
  const state = await settled(session, session.open(startingAt(vehicle)));
  assert.equal(checkStatus(state), 'failed', `${vehicle.name} passes its check`);
  const refusals = state.check!.report.refusals;
  assert.ok(refusals.length > 0);
  assert.equal(state.preview, null);
  const outline = state.outline ?? fail('no outline after opening');
  assert.ok(outline.elements.length > 0);
  const read = await readEveryElement(session, outline.elements);
  assert.equal(session.state.preview, null);
  return [
    `${vehicle.name}: opened, check refused '${refusals[0]!.message}' (${refusals.length} refusal${refusals.length === 1 ? '' : 's'}), no preview,`,
    `  ${outline.elements.length} elements outlined, ${read.properties} properties read`,
  ].join('\n');
}

/**
 * The single rigid body, started as a new project from its template: one free
 * rigid body, no contact record, a check that passes, no project file and
 * nothing unsaved, and a drawing of the body's parts with no wheel and no
 * wheel section. A template that cannot be read is refused and the new
 * project stays open.
 */
async function checkSingleBody(origin: string, startingPoint: ProjectStartingPoint): Promise<string> {
  const send = modelingServerCommandChannel(origin);
  const session = new VehicleEditingSession(send);
  let state = await settled(session, session.start(await fetchVehicleProjectsDirectory(origin), null));
  state = await openedDiscardingChanges(session, startingAt(startingPoint));
  const outline = state.outline ?? fail('no outline after starting');
  const attachedKind = state.elementKinds.find((kind) => kind.attachment !== null) ?? fail('no kind is described as attached');
  assert.deepEqual(
    outline.elements.filter((element) => element.kind !== attachedKind.kind),
    state.visualGeometry?.parts.map((part) => part.element),
    'every other element of the single body is a visual part',
  );
  const bodies = outline.elements.filter((element) => element.kind === attachedKind.kind);
  assert.equal(bodies.length, 1);
  const body = bodies[0]!;
  assert.equal(checkStatus(state), 'passed', `${startingPoint.name} does not pass its check: ${checkReasons(state)}`);
  assert.deepEqual([state.vehicleProjectFile, state.hasUnsavedChanges, state.revision, state.canUndo], [null, false, 0, false]);
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: null });
  const rawOutline = await (await fetch(`${origin}/api/command`, { method: 'POST', body: JSON.stringify({ id: 0, command: 'get_outline' }) })).json();
  assert.equal(rawOutline.result.contact_record_present, false, `${startingPoint.name} starts with a contact record`);
  state = await settled(session, session.select({ element: body }));
  assert.ok(readsFree(state.attachment), `${body.name} does not move freely`);

  const visualDefinition = state.visualGeometry ?? fail(`${startingPoint.name} starts without drawable geometry`);
  assert.deepEqual(visualDefinition.problems, []);
  assert.equal(visualDefinition.wheelSections.size, 0, 'the single body states a wheel section');
  const preview = state.preview ?? fail('no preview after a passed check');
  assert.deepEqual(
    preview.rigidBodies.map((drawing) => drawing.element),
    [body],
  );
  assert.deepEqual(preview.wheels, []);
  const parts = assignPartsToDrawnBodies(visualDefinition, preview);
  assert.deepEqual(parts.withoutBody, []);
  const bodyParts = parts.byBody.get(elementKey(body)) ?? [];
  assert.ok(bodyParts.length > 0, `${body.name} is drawn with no part`);

  const opened = state.outline;
  await session.open(startingAt({ ...startingPoint, openArguments: { ...startingPoint.openArguments, name: 'no_such_template' } }));
  const refusal = session.state.commandRefusal ?? fail('a template that cannot be read was opened');
  assert.equal(session.state.outline, opened, 'a refused template changed what is open');
  return [
    `${startingPoint.name}: started by ${startingPoint.openCommand} as the new project '${outline.vehicleName}' with no file and nothing unsaved:`,
    `  one ${attachedKind.kind} '${body.name}', free, no contact record, check passed, drawn with ${bodyParts.length} part${bodyParts.length === 1 ? '' : 's'} (${bodyParts.map((part) => part.kind).join(', ')}) and no wheel section;`,
    `  a template that cannot be read refused: '${refusal.message}'`,
  ].join('\n');
}

/** What get_session says now. */
async function serviceSession(send: SendCommand): Promise<ServiceSessionDescription> {
  const answer = await send('get_session');
  if (!answer.ok) fail(`get_session was refused: ${answer.refusal.message}`);
  return readServiceSessionDescription(answer.result);
}

/** Opens the choice, discarding the unsaved changes the session asks about first. */
async function openedDiscardingChanges(session: VehicleEditingSession, choice: OpenChoice): Promise<SessionState> {
  await session.open(choice);
  if (session.state.pendingOpen !== null) await session.discardChangesAndOpen();
  return settled(session, Promise.resolve());
}

/** The saved project's name; the folder starts empty. */
const savedProjectName = 'check_service_saved_gz18';

/**
 * Saving and opening a project through the interface's session, in the
 * folder of projects the server was started with, which starts empty. The
 * edited value is found by its description, as in checkVehicle.
 */
async function checkProjectSaving(origin: string, gz18: ProjectStartingPoint, irw: ProjectStartingPoint): Promise<string> {
  const send = modelingServerCommandChannel(origin);
  const directory = await fetchVehicleProjectsDirectory(origin);
  const session = new VehicleEditingSession(send);
  // The checks before left a session open: the start resumes it, as a reload of the page would.
  let state = await settled(session, session.start(directory, null));
  assert.ok(state.vehicle !== null && state.outline !== null, 'the start did not resume the open session');
  assert.equal((await serviceSession(send)).open, true);

  state = await openedDiscardingChanges(session, startingAt(gz18));
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: null });
  assert.equal(state.hasUnsavedChanges, false);
  const opened = state.outline ?? fail('no outline after opening');
  const numbers = await editableNumbers(session, opened.elements.filter((element, index) => opened.elements.findIndex((other) => other.kind === element.kind) === index));
  const edited = numbers.find((entry) => entry.property.value! > 0) ?? fail('no editable positive number');
  const doubled = 2 * edited.property.value!;
  assert.equal(await session.setProperty({ element: edited.element }, edited.property.name, doubled), true);
  assert.equal(session.state.hasUnsavedChanges, true);
  const { revision: revisionBeforeSaving, canUndo: canUndoBeforeSaving, canRedo: canRedoBeforeSaving } = session.state;

  // A name the service refuses stays at the dialog with its reason, and nothing is written.
  await session.startSaveAs();
  await session.saveAs('not a project name', false);
  const refusedDialog = session.state.saveAs ?? fail('a refused Save as closed its dialog');
  const refusal = refusedDialog.refusal ?? fail('the service took a name with spaces in it');
  assert.equal(refusedDialog.name, 'not a project name');
  assert.deepEqual(await readdir(directory), ['examples'], 'a refused Save as wrote into the folder');

  // Save as: written, the vehicle renamed in one revision, the session tied to the file.
  state = await settled(session, session.saveAs(savedProjectName, false));
  assert.equal(state.saveAs, null, `Save as was refused: ${state.saveAs?.refusal}`);
  assert.deepEqual(state.vehicleProjectFile, { directory, name: savedProjectName });
  assert.equal(state.hasUnsavedChanges, false);
  assert.equal(state.outline?.vehicleName, savedProjectName);
  assert.equal(state.revision, revisionBeforeSaving + 1);
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: { directory, name: savedProjectName } });
  const expectedEntries = ['examples', savedProjectName + '.vehicle_project.json'].sort();
  assert.deepEqual((await readdir(directory)).sort(), expectedEntries);
  const savedOutline = state.outline!;
  const savedCheck = checkStatus(state);

  // The name is the document's identity, not an edit: no undo step, and undoing the edit before keeps the name.
  assert.deepEqual([state.canUndo, state.canRedo], [canUndoBeforeSaving, canRedoBeforeSaving], 'Save as changed what can be undone or redone');
  state = await settled(session, session.undo());
  assert.equal(state.outline?.vehicleName, savedProjectName, 'undo after Save as brought an earlier name back');
  assert.equal(state.hasUnsavedChanges, true);
  state = await settled(session, session.redo());
  assert.equal(state.hasUnsavedChanges, false, 'redo back to the saved state left changes unsaved');

  // The folder lists the project.
  state = await settled(session, session.showOpenChoices());
  assert.deepEqual(state.vehicleProjects, [savedProjectName]);
  session.leaveOpenChoices();

  // IRW, from its files: no file, nothing to ask about after the save.
  await session.open(startingAt(irw));
  state = await settled(session, Promise.resolve());
  assert.equal(state.pendingOpen, null, 'the session asked about unsaved changes right after saving');
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: null });
  assert.notEqual(state.outline?.vehicleName, savedProjectName);

  // The project again, as it was saved.
  state = await settled(session, session.open({ source: 'vehicle_project', name: savedProjectName }));
  assert.deepEqual(state.vehicleProjectFile, { directory, name: savedProjectName });
  assert.deepEqual([state.revision, state.canUndo, state.hasUnsavedChanges], [0, false, false]);
  assert.deepEqual(state.outline, savedOutline);
  assert.equal(checkStatus(state), savedCheck);
  state = await settled(session, session.select({ element: edited.element }));
  assert.equal(state.properties.find((property) => property.name === edited.property.name)?.value, doubled);
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: { directory, name: savedProjectName } });

  // Unsaved changes follow undo; Save writes to the file and leaves nothing unsaved.
  const tripled = 3 * edited.property.value!;
  assert.equal(await session.setProperty({ element: edited.element }, edited.property.name, tripled), true);
  assert.equal(session.state.hasUnsavedChanges, true);
  state = await settled(session, session.undo());
  assert.equal(state.hasUnsavedChanges, false, 'undoing the one edit since opening left changes unsaved');
  assert.equal(await session.setProperty({ element: edited.element }, edited.property.name, tripled), true);
  state = await settled(session, session.save());
  assert.equal(state.hasUnsavedChanges, false);
  assert.deepEqual((await readdir(directory)).sort(), expectedEntries);
  assert.deepEqual(await serviceSession(send), { open: true, modelOnly: false, sourceFile: null, vehicleProjectFile: { directory, name: savedProjectName } });

  return [
    `GZ18 saved as a project: ${edited.element.name}'s ${edited.property.name} doubled, a name with spaces refused at the dialog ('${refusal}'),`,
    `  saved as '${savedProjectName}' at revision ${revisionBeforeSaving + 1} with the vehicle renamed and no undo step: undo kept the name, redo was saved again,`,
    `  the folder listed [${savedProjectName}], IRW opened with no file,`,
    `  the project opened again at revision 0 with its ${savedOutline.elements.length} elements and the doubled value, check ${savedCheck};`,
    `  changes unsaved after an edit and none after its undo, Save left nothing unsaved; get_session named the file at each stage`,
  ].join('\n');
}

async function checkEmptyRailProject(origin: string, startingPoint: (name: string) => ProjectStartingPoint, directory: string, simulate: string) {
  const send = modelingServerCommandChannel(origin);
  const accepted = async (command: string, fields: Record<string, unknown> = {}) => {
    const answer = await send(command, fields);
    if (!answer.ok) fail(command + ': ' + answer.refusal.message);
    return answer.result;
  };
  const exampleInstance = (name: string, example: string) => ({
    name, definition: { file: startingPoint(example).exampleFile! },
  });
  const firstCar = exampleInstance('first', 'GZ18');
  const userData = join(directory, 'examples');
  const userCar = join(userData, 'vehicle_library/gz18');
  const { wheel, computation } = JSON.parse(await readFile(join(userCar, 'contact_record.json'), 'utf8'));
  const profileFile = join(userData, wheel.profile.profile_path);
  const profile = JSON.parse(await readFile(profileFile, 'utf8'));
  profile.vertical_meters[0] += 0.000001;
  await writeFile(profileFile, JSON.stringify(profile));

  await accepted('open_vehicle_project', { file: firstCar.definition.file });
  const subject = { element: { kind: 'rigid_body', name: 'front_bogie_frame' } };
  const position = readProperties(await accepted('get_properties', { subject }))
    .find((field) => field.name === 'initial_state.position_meters')!;
  assert.ok(position.valueKind === 'vector3' && position.value);
  const station = 7.850001;
  await accepted('set_property', { subject, property: position.name, value: [station, ...position.value.slice(1)] });
  await accepted('save_vehicle_project');

  const emptyRail = startingPoint('empty_rail');
  await accepted(emptyRail.openCommand, emptyRail.openArguments);
  const name = 'composed';
  await accepted('save_vehicle_project_as', { directory, name });
  const project = async () => JSON.parse(await readFile(join(directory, name + '.vehicle_project.json'), 'utf8'));
  const empty = await project();
  assert.deepEqual(empty.model.vehicle_definition.rigid_bodies, []);
  assert.equal(empty.run.wheel_rail_contact, null);
  assert.equal(empty.run.track.irregularity, null);

  const first = await accepted('add_instance', firstCar) as { note: { en: string; zh: string } };
  assert.ok(first.note.en && first.note.zh);
  const conflict = await send('add_instance', exampleInstance('different', 'IRW'));
  assert.ok(!conflict.ok);
  assert.deepEqual(conflict.refusal.subject, { instance: 'different' });
  assert.equal(conflict.refusal.property, 'profile.profile_identifier');
  await accepted('save_vehicle_project');
  const saved = await project();
  assert.deepEqual(saved.model.subsystems.map((instance: { name: string }) => instance.name), ['first']);
  const bodies = saved.model.subsystems[0].model.initial_state.free_bodies;
  assert.equal(bodies.find((body: { body_name: string }) => body.body_name === 'front_bogie_frame').position_meters.x, station);
  assert.deepEqual(saved.run.wheel_rail_contact.parameters, { wheel: { ...wheel, profile }, computation });
  const startup = JSON.parse(await readFile(join(userCar, 'startup_states/moving_startup_60kmh.json'), 'utf8'));
  assert.deepEqual(saved.run.wheel_rail_contact.rail_profile_vertical_datum, {
    rail_profile_identifier: startup.wheel_rail_binding.rail_profile_identifier,
    offset_meters: startup.rail_profile_reference_vertical_offset_meters,
  });
  assert.equal(saved.run.load_condition_identifier, startup.load_condition_identifier);
  await accepted('undo');
  await accepted('save_vehicle_project');
  assert.deepEqual(await project(), empty);
  await accepted('redo');
  await accepted('set_property', { subject: { settings: 'simulation_settings' }, property: 'series_force_absolute_tolerance_newtons', value: 0.1 });
  await accepted('set_property', { subject: { settings: 'simulation_settings' }, property: 'duration_seconds', value: '0.003' });
  const snapshot = join(directory, 'first-car-snapshot');
  const frozen = await accepted('freeze_project', { directory: snapshot }) as { file: string };
  const document = JSON.parse(await readFile(frozen.file, 'utf8'));
  assert.deepEqual(document.run.wheel_rail_contact.parameters.wheel.profile, profile);
  const output = join(directory, 'first-car-results');
  execFileSync(simulate, [frozen.file, '--data-root', snapshot, '--output', output]);
  const result = await accepted('open_result', { result_directory: output }) as { has_scene: boolean };
  assert.ok(result.has_scene);
  return 'edited single-car example: saved station, adopted copied wheel points and rail datum, located the wheel conflict, undid and redid the addition, ran the snapshot without the source library and opened its recorded scene';
}

async function checkAddedSubsystem(origin: string, startingPoint: ProjectStartingPoint, directory: string, simulate: string) {
  const send = modelingServerCommandChannel(origin);
  const accepted = async (command: string, fields: Record<string, unknown>) => {
    const answer = await send(command, fields);
    if (!answer.ok) fail(answer.refusal.message);
    return answer.result;
  };
  await accepted(startingPoint.openCommand, startingPoint.openArguments);
  const sources = join(directory, 'input');
  await mkdir(sources);
  const cube = JSON.parse(await readFile(join(repositoryRoot!, 'apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json'), 'utf8'));
  cube.run = null;
  const mechanics = cube.model.vehicle_definition;
  const mechanicsFile = join(sources, 'mechanics.json');
  await writeFile(mechanicsFile, JSON.stringify(mechanics));
  cube.model.vehicle_definition = { file: 'mechanics.json' };
  await writeFile(join(sources, 'cube.json'), JSON.stringify(cube));
  cube.model.subsystems.push({ name: 'nested', definition: { file: 'cube.json' }, initial_values: {} });
  const file = join(sources, 'pair.vehicle_project.json');
  await writeFile(file, JSON.stringify(cube));
  const choices = await accepted('list_definitions', { directory: sources }) as DefinitionChoices;
  assert.deepEqual(choices.projects, [{ name: 'pair', file }]);
  await accepted('add_instance', { name: 'left', definition: { file: choices.projects[0]!.file } });
  mechanics.rigid_bodies[0].mass_kilograms = 2;
  await writeFile(mechanicsFile, JSON.stringify(mechanics));
  await accepted('add_instance', { name: 'right', definition: { file } });
  for (const [name, mass] of [['left/body', 1], ['left/nested/body', 1], ['right/body', 2], ['right/nested/body', 2]]) {
    const fields = readProperties(await accepted('get_properties', { subject: { element: { kind: 'rigid_body', name } } }));
    assert.equal(fields.find((field) => field.name === 'mass_kilograms')!.value, mass);
  }
  const directoryOfSnapshot = join(directory, 'frozen');
  const part = { element: { kind: 'visual_box', name: 'left/nested/body_cube' } };
  await accepted('set_property', { subject: part, property: 'color', value: '#822845' });
  const saved = { directory, name: 'painted_pair' };
  await accepted('save_vehicle_project_as', saved);
  await accepted('open_vehicle_project', saved);
  const frozen = await accepted('freeze_project', { directory: directoryOfSnapshot }) as { file: string };
  await rm(sources, { recursive: true });
  const output = join(directory, 'added-subsystems-result');
  execFileSync(simulate, [frozen.file, '--data-root', directoryOfSnapshot, '--output', output]);
  await accepted('set_property', { subject: part, property: 'color', value: '#178258' });
  const scene = await accepted('read_scene', { result_directory: output }) as RecordedScene;
  assert.deepEqual(scene.description.bodies.map((body) => body.name), ['body', 'left.body', 'left.nested.body', 'right.body', 'right.nested.body']);
  const boxes = scene.assets.visual_definition!.parts.filter(p => p.shape === 'box');
  assert.equal(boxes.length, 5);
  assert.deepEqual(boxes.filter(p => p.color !== undefined).map(p => [p.name, p.color]), [['left.nested.body_cube', '#822845']]);
  return 'nested imports keep their own masses and colours; the frozen project runs without its sources and the recorded parts keep their colours after a later edit';
}

async function checkOwnedInstances(origin: string, directory: string, simulate: string) {
  const send = modelingServerCommandChannel(origin);
  const accepted = async (command: string, fields: Record<string, unknown> = {}) => {
    const answer = await send(command, fields);
    if (!answer.ok) fail(command + ': ' + answer.refusal.message);
    return answer.result;
  };
  const json = async (file: string) => JSON.parse(await readFile(file, 'utf8'));
  const sources = join(directory, 'train-sources');
  await mkdir(sources);
  const car = await json(library('gz18', 'subsystem.json'));
  for (const ref of [car.model.initial_state.from_resolved_startup, car.model.wheel_rail_contact_declaration.from_contact_record,
                     car.model.visual_definition]) {
    const local = basename(ref.file);
    await copyFile(library('gz18', ref.file), join(sources, local));
    ref.file = local;
  }
  const mechanics = await json(library('gz18', car.model.vehicle_definition.file));
  const bogie = mechanics.rigid_bodies.find((body: { name: string }) => body.name === 'front_bogie_frame');
  assert.equal(bogie.mass_kilograms, 8900);
  car.model.vehicle_definition = mechanics;
  await writeFile(join(sources, 'car.json'), JSON.stringify(car));
  bogie.mass_kilograms = 9000;
  await writeFile(join(sources, 'heavier-car.json'), JSON.stringify(car));

  const train = await json(library('gz18', 'consists', 'three_car.json'));
  train.run = await json(join(repositoryRoot!, 'tests/vehicle_project/subsystems/rail_run.json'));
  train.run.simulation.duration_nanoseconds = 10_000_000;
  for (const instance of train.model.subsystems) instance.definition = { file: 'car.json' };
  const original = join(sources, 'train.vehicle_project.json');
  await writeFile(original, JSON.stringify(train));
  train.model.subsystems[1].definition.file = 'heavier-car.json';
  const reference = join(sources, 'reference.vehicle_project.json');
  await writeFile(reference, JSON.stringify(train));

  const run = async (file: string, dataRoot: string, name: string) => {
    const output = join(directory, name);
    execFileSync(simulate, [file, '--data-root', dataRoot, '--output', output]);
    return readFile(join(output, 'continuous_states.tsv'));
  };
  const unchanged = await run(original, repositoryRoot!, 'all-original');
  const expected = await run(reference, repositoryRoot!, 'middle-heavier');
  assert.ok(!unchanged.equals(expected), 'changing only the middle bogie must affect this run');

  const property = 'mass_kilograms';
  const subject = (name: string) => ({ element: { kind: 'rigid_body', name: name + '/front_bogie_frame' } });
  const masses = async () => {
    const values = [];
    for (const name of ['car_1', 'car_2', 'car_3']) {
      const fields = readProperties(await accepted('get_properties', { subject: subject(name) }));
      values.push(fields.find((field) => field.name === property)!.value);
    }
    return values;
  };
  await accepted('open_vehicle_project', { name: 'train', directory: sources });
  await accepted('set_property', { subject: subject('car_2'), property, value: 9000 });
  const draftDirectory = join(directory, 'unsaved-train');
  const draft = await accepted('freeze_project', { directory: draftDirectory }) as { file: string };
  assert.ok((await run(draft.file, draftDirectory, 'unsaved-result')).equals(expected),
    'freezing the unsaved edit must use the new mass of the middle bogie');
  await rm(sources, { recursive: true });
  await accepted('undo');
  assert.deepEqual(await masses(), [8900, 8900, 8900]);
  await accepted('redo');
  assert.deepEqual(await masses(), [8900, 9000, 8900]);
  const saved = { directory, name: 'edited_train' };
  await accepted('save_vehicle_project_as', saved);
  await accepted('open_vehicle_project', saved);
  assert.deepEqual(await masses(), [8900, 9000, 8900]);
  const copy = { directory, name: 'other_train' };
  await accepted('save_vehicle_project_as', copy);
  await accepted('open_vehicle_project', copy);
  assert.deepEqual(await masses(), [8900, 9000, 8900]);
  await accepted('set_property', { subject: { element: { kind: 'fixed_frame', name: 'car_2/front_coupler_mount' } },
    property: 'name', value: 'mount.front' });
  const coupler = { element: { kind: 'point_to_point_hysteretic_spring', name: 'coupler_12' } };
  const fields = readProperties(await accepted('get_properties', { subject: coupler }));
  assert.equal(fields.find((field) => field.name === 'opposite_frame_name')!.value, 'car_2/mount.front');
  const snapshot = join(directory, 'train-snapshot');
  const frozen = await accepted('freeze_project', { directory: snapshot }) as { file: string };
  const moved = join(directory, 'relocated-train');
  await rename(snapshot, moved);
  const actual = await run(join(moved, basename(frozen.file)), moved, 'owned-result');
  assert.ok(actual.equals(expected), 'the frozen train must match the independently specified 8900/9000/8900 kg train');
  return 'owned instances: undo, redo, reopen and Save As preserve the three masses; after renaming a nested mount, the relocated snapshot matches the reference continuous states';
}

async function checkBackgroundJob(origin: string, startingPoint: ProjectStartingPoint, directory: string): Promise<string> {
  const send = modelingServerCommandChannel(origin);
  const accepted = async (command: string, fields?: Record<string, unknown>) => {
    const answer = await send(command, fields);
    if (!answer.ok) fail(`${command}: ${answer.refusal.message}`);
    return answer;
  };
  const requestJob = async (command: string, fields?: Record<string, unknown>) =>
    ((await accepted(command, fields)).result as { job: ProjectJob }).job;
  const waitForJob = async (running?: (job: ProjectJob) => boolean) => {
    for await (const _ of setInterval(250, undefined, { signal: AbortSignal.timeout(60000) })) {
      const job = await requestJob('get_job');
      if (job.status !== 'running' || running?.(job)) return job;
    }
    throw new Error('timed out waiting for the background job');
  };
  const duration = { subject: { settings: 'simulation_settings' }, property: 'duration_seconds' };
  await accepted(startingPoint.openCommand, startingPoint.openArguments);
  await accepted('generate_track_irregularity', { spectrum: 'aar5' });
  await accepted('set_property', { ...duration, value: '-1' });
  const invalid = readCheckReport((await accepted('check')).result);
  const refusal = await send('start_job');
  assert.deepEqual(refusal, { ok: false, refusal: invalid.refusals[0] });
  await accepted('set_property', { subject: duration.subject, property: 'frame_period_seconds', value: '0.0015' });
  await accepted('set_property', { ...duration, value: '0.002' });
  const checked = readCheckReport((await accepted('check')).result);
  assert.ok(checked.passed && checked.warnings.length > 0);
  const job = await requestJob('start_job');
  await accepted('set_property', { ...duration, value: '0.004' });
  await accepted('undo');
  await accepted('save_vehicle_project_as', { directory, name: 'after_start' });
  const completed = await waitForJob();
  assert.equal(completed.status, 'completed', completed.reason ?? '');
  assert.deepEqual([completed.job_id, completed.time_seconds], [job.job_id, 0.002]);
  assert.ok(completed.result_directory);
  const metadata = JSON.parse(await readFile(join(completed.result_directory, 'metadata.json'), 'utf8'));
  assert.deepEqual([metadata.vehicle_name, metadata.terminal_time_nanoseconds], [job.project_name, 2000000]);
  assert.equal(await readFile(join(completed.result_directory, 'COMPLETE'), 'utf8'), `${metadata.sample_count} samples\n`);

  await accepted('set_property', { ...duration, value: '0.004' });
  await requestJob('start_job');
  const longer = await waitForJob();
  assert.equal(longer.status, 'completed', longer.reason ?? '');
  assert.ok(longer.result_directory);
  const listed = (await accepted('list_results')).result as { results: { result_directory: string; project_name: string }[] };
  assert.deepEqual(new Set(listed.results.map((entry) => entry.result_directory)), new Set([completed.result_directory, longer.result_directory]));

  const table = 'observations.tsv';
  const first = { result_directory: completed.result_directory, table };
  type ResultSummary = { start_time_nanoseconds: number; terminal_time_nanoseconds: number; tables: string[]; has_scene: boolean };
  const opened = (await accepted('open_result', first)).result as ResultSummary;
  assert.deepEqual([opened.start_time_nanoseconds, opened.terminal_time_nanoseconds, opened.has_scene], [0, 2000000, true]);
  assert.ok(opened.tables.includes(table));
  const scene = (await accepted('read_scene', first)).result as {
    description: { bodies: unknown[]; wheel_placements: unknown[] };
    assets: { visual_definition: unknown; track_drawing: unknown }; frame_count: number;
  };
  assert.equal(scene.frame_count, 3);
  assert.ok(scene.description.wheel_placements.length && scene.assets.visual_definition && scene.assets.track_drawing);
  const { channels } = (await accepted('list_channels', first)).result as {
    channels: { quantity: string; title: { en: string; zh: string }; unit: string; column_name: string }[];
  };
  const lateral = channels.findIndex((channel) => channel.quantity === 'lateral_meters');
  assert.ok(lateral >= 0);
  assert.equal(channels[lateral]!.unit, 'm');
  assert.match(channels[lateral]!.title.zh, /横/);
  assert.ok(channels[lateral]!.title.en.length);
  // Ask both windows for the same channel up to 4 ms, switching back without another open.
  for (const [result_directory, lastNanoseconds] of [[longer.result_directory, 4000000], [completed.result_directory, 2000000]] as const) {
    const { curves } = (await accepted('read_curves', {
      result_directory, table, channel_indices: [lateral], start_nanoseconds: 1000000, end_nanoseconds: 4000000, pixel_width: 100,
    })).result as { curves: { segments: [number, number][][] }[] };
    const [points] = curves[0]!.segments;
    assert.equal(points![0]![0], 1000000);
    assert.equal(points!.at(-1)![0], lastNanoseconds);
    const { frames } = (await accepted('read_scene_frames', {
      result_directory, start_nanoseconds: 1750000, end_nanoseconds: lastNanoseconds,
    })).result as { frames: { time_nanoseconds: number; bodies: unknown[] }[] };
    assert.deepEqual(frames.map((frame) => frame.time_nanoseconds),
      lastNanoseconds === 4000000 ? [1500000, 3000000, 4000000] : [1500000, 2000000]);
    assert.equal(frames[0]!.bodies.length, scene.description.bodies.length);
  }

  const tablesOnly = join(directory, 'tables-only');
  await mkdir(tablesOnly);
  for (const file of ['metadata.json', table])
    await copyFile(join(completed.result_directory, file), join(tablesOnly, file));
  const withoutScene = (await accepted('open_result', { result_directory: tablesOnly })).result as ResultSummary;
  assert.equal(withoutScene.has_scene, false);
  const window = { table, channel_indices: [lateral], start_nanoseconds: 0, end_nanoseconds: 2000000, pixel_width: 100 };
  assert.deepEqual((await accepted('read_curves', { result_directory: tablesOnly, ...window })).result,
                   (await accepted('read_curves', { ...first, ...window })).result);
  const [columns, ...rows] = (await readFile(join(tablesOnly, table), 'utf8')).trimEnd().split('\n').map(line => line.split('\t'));
  const timeColumn = columns!.indexOf('time_nanoseconds');
  const valueColumn = columns!.indexOf(channels[lateral]!.column_name);
  const row = rows.find(fields => fields[timeColumn] === '1500000')!;
  assert.deepEqual((await accepted('read_sample', {
    result_directory: tablesOnly, table, channel_indices: [lateral], time_nanoseconds: 1750000,
  })).result, { time_nanoseconds: 1500000, values: [Number(row[valueColumn])] });

  await accepted('set_property', { ...duration, value: '20' });
  await requestJob('start_job');
  const advancing = await waitForJob((job) => job.phase === 'advance' && (job.time_seconds ?? 0) > 0);
  assert.equal(advancing.status, 'running', advancing.reason ?? '');
  const cancelled = await requestJob('cancel_job', { job_id: advancing.job_id });
  assert.equal(cancelled.status, 'cancelled');

  await accepted('set_property', { subject: duration.subject, property: 'maximum_internal_steps_per_advance', value: '1' });
  await requestJob('start_job');
  const failed = await waitForJob();
  assert.equal(failed.status, 'failed');
  assert.ok(failed.failure_record);
  const failure = JSON.parse(await readFile(failed.failure_record, 'utf8'));
  assert.equal(failure.numerical_failure_reason, 'advance_work_budget_exhausted');
  assert.equal(failed.reason, failure.original_message);
  return 'background jobs: located refusal, warning-only snapshot completion, cancellation and recorded integration failure; curves and scene windows from two results, curves from a table-only result';
}

// The starting points exactly as serve:starting-points offers them, and the vehicle that does not fit; any free
// port; a temporary folder of projects, removed at the end.
const startingPoints = await readProjectStartingPointCatalogue(fileURLToPath(new URL('../project_starting_point_catalogue.json', import.meta.url)));
const workDirectory = await mkdtemp(join(tmpdir(), 'orvd-check-service-'));
try {
  const vehicleProjectsDirectory = join(workDirectory, 'projects');
  await mkdir(vehicleProjectsDirectory);
  const dataRoot = join(workDirectory, 'data');
  await cp(join(repositoryRoot, 'vehicle_library'), join(dataRoot, 'vehicle_library'), {
    recursive: true, filter: (path) => basename(path) !== 'reference_models',
  });
  await symlink(resolve(repositoryRoot, 'track_library'), join(dataRoot, 'track_library'));
  const nonFittingVehicle = await vehicleWithMissingWheel(workDirectory, startingPoints.find((entry) => entry.name === 'IRW') ?? fail('missing IRW starting point'));
  const options = {
    servicePath: resolve(servicePath),
    jobCommand: resolve(jobCommand),
    resultCommand: resultCommand && resolve(resultCommand),
    dataRoot,
    host: '127.0.0.1',
    port: 0,
    staticDirectory: fileURLToPath(new URL('../dist', import.meta.url)),
    startingPoints: [...startingPoints, nonFittingVehicle],
    vehicleProjectsDirectory,
    terminal: null,
  };
  const server = await startVehicleModelingHttpServer(options, (ending) => {
    console.error(`check-service: the service ${ending}`);
    process.exit(1);
  });
  try {
    const origin = `http://127.0.0.1:${server.port}`;
    const offered = await fetchProjectStartingPoints(origin);
    const named = (name: string): ProjectStartingPoint => offered.find((startingPoint) => startingPoint.name === name) ?? fail(`the catalogue has no ${name}`);
    console.log(await checkVehicle(origin, named('GZ18')));
    console.log(await checkVehicle(origin, named('IRW')));
    console.log(await checkNonFittingVehicle(origin, named(nonFittingVehicle.name)));
    console.log(await checkSingleBody(origin, named('single_body')));
    console.log(await checkAttachments(origin, named('GZ18'), true));
    console.log(await checkAttachments(origin, named('IRW'), false));
    console.log(await checkStructuralEditing(origin, named('GZ18')));
    console.log(await checkOrientationEditing(origin, named('GZ18')));
    console.log(await checkSettings(origin, named('GZ18')));
    console.log(await checkSequences(origin, named('GZ18')));
    console.log(await checkProjectSaving(origin, named('GZ18'), named('IRW')));
    if (jobCommand && resultCommand)
      console.log(await checkAddedSubsystem(origin, named('single_body'), vehicleProjectsDirectory, resolve(jobCommand)));
    console.log(await checkOwnedInstances(origin, vehicleProjectsDirectory, resolve(jobCommand)));
    console.log(await checkBackgroundJob(origin, named('GZ18'), vehicleProjectsDirectory));
    await rename(join(dataRoot, 'vehicle_library'), join(workDirectory, 'moved-vehicle-library'));
    console.log(await checkEmptyRailProject(origin, named, vehicleProjectsDirectory, resolve(jobCommand)));
    console.log('check-service: passed');
  } catch (error) {
    console.error(`check-service: ${error instanceof Error ? error.message : String(error)}`);
    process.exitCode = 1;
  } finally {
    await server.close();
  }
} finally {
  await rm(workDirectory, { recursive: true, force: true });
}
