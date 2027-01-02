import { isDeepStrictEqual } from 'node:util';
import type { SendCommand } from '../src/service/modeling_server_command_channel.ts';
import { readAnswer } from '../src/service/vehicle_modeling_service_protocol.ts';

// An in-memory stand-in for orvd_vehicle_modeling_service that follows its
// protocol: kinds described with their titles and properties, revisions that
// only grow, undo and redo, a check that refuses any negative number outside
// a rotation, and a preview that only a passing check replaces, of the
// elements that still exist. Edits are refused as the real service refuses
// them: a missing target, a name already taken in its kind, a reference to
// nothing of a kind it may name, a required reference left out, a read-only
// property. Removing an element removes everything that refers to it, and a
// rename updates every reference to the renamed element. Kinds, settings and
// titles are made up on purpose: the interface must not depend on them.
//
// Properties belong to subjects: an element, or settings, which are read and
// edited like an element's properties, and an edit of which is one undo step.
// The model tree is made from the records alone: bodies with their frames
// under them, one list of joints tagged by kind, whose "+" attaches a body,
// one list of forces tagged by kind, carriers with their interfaces under
// them, a frame or an interface whose owner the project does not have under
// "owner not found" in the same domain, settings rows, and rows not provided
// yet.
//
// How a body is attached is read from the records alone, as the contract
// decides: bodies related by joints form a group, and a group without a loop
// and with exactly one free body has every other body hanging on the joint on
// its way to the free one; without a free body its bodies are unattached, and
// with a loop or several free bodies they are conflicting. A body is created
// with its attachment and changes it in one edit: a joint is created in no
// other way, a body that becomes free gets the properties only a free body
// has, at zero, and loses its joint, and one that takes a joint loses them,
// and the joint it hung on, whose references move to the new joint where they
// may name it; a body on a joint cannot be given them. What the real service
// refuses is refused here, the joint as the subject of a refusal about the
// joint.
//
// Projects are kept in memory by name, in the one folder the fake is given:
// another folder cannot be read, a folder made unwritable refuses every save,
// and a name is refused as the service refuses it. Saving as renames the
// vehicle in the whole undo and redo history, with one revision and no undo
// step: the name is the document's identity, not an edit. Unsaved changes
// follow undo and redo: every edit makes a project state of its own, and the
// session has unsaved changes while its state is not the one last saved or
// opened. get_session and list_vehicle_projects are answered while nothing is
// open, with the session's fields null.
//
// A template is a project file kept elsewhere, by its folder and name: a new
// session is opened over it as over a vehicle's own files, with no project
// file and nothing unsaved; one that cannot be read is refused, and the
// session that was open stays.
//
// A rotation is given as three finite angles in radians and is then held as
// the service holds it: the matrix R = Rz(yaw) Ry(pitch) Rx(roll), read back
// with the angles that give it in the service's ranges, roll and yaw in
// (-pi, pi] and pitch in [-pi/2, pi/2], yaw 0 where pitch is a quarter turn. A
// record may hold what is no rotation, read as it is: a matrix with no
// angles, or, for a quaternion not of unit length, neither part.

export interface FakeTitle {
  en: string;
  zh: string;
}

export interface FakePropertyDescription {
  name: string;
  value_kind: string;
  editable: boolean;
  section?: FakeTitle;
  component_titles?: FakeTitle[];
  referenced_kinds?: string[];
  optional?: boolean;
  choices?: string[];
  row_fields?: string[];
}

/** How the elements of a kind are attached, as describe_element_kinds states it. */
export interface FakeAttachmentDescription {
  title: FakeTitle;
  free_title: FakeTitle;
  joint_title: FakeTitle;
  held_at_title: FakeTitle;
  joint_kinds: string[];
  body_end_property: string;
  other_end_property: string;
  frames_it_can_be_held_at: Element[];
  free_only_properties: string[];
}

export interface FakeKind {
  kind: string;
  title: FakeTitle;
  properties: FakePropertyDescription[];
  attachment?: FakeAttachmentDescription;
}

export interface FakeElement {
  kind: string;
  name: string;
  /** Values by property name, apart from the element's own name. */
  values: Record<string, unknown>;
  /** Whether the record states that the body moves freely in the world. */
  free?: boolean;
}

/** How a body is held, read from the records: the state, and the joint it hangs on. */
type Holding = { state: 'free' | 'hangs' | 'unattached' | 'loop' | 'several_free'; joint: FakeElement | null };

/** Settings by the word the service names them with: their properties, and the values they hold. */
export interface FakeSettings {
  word: string;
  properties: FakePropertyDescription[];
  values: Record<string, unknown>;
}

export interface FakeVehicle {
  vehicleName: string;
  kinds: FakeKind[];
  elements: FakeElement[];
  settings: FakeSettings[];
  /** The preview lists, without project_revision. */
  drawings: Record<string, unknown>;
}

interface Element {
  kind: string;
  name: string;
}

type Subject = { element: Element } | { settings: string };

interface FakeTreeNode {
  key: string;
  title: FakeTitle | null;
  subject: Subject | null;
  provided: boolean;
  note: FakeTitle | null;
  creates: { kind: string; fixed_properties: Record<string, unknown> }[];
  actions: [];
  attaches: Element[];
  children: FakeTreeNode[];
}

/** What an edit changes and undo restores, with the state's own number: no two edits make the same state. */
interface ProjectState {
  vehicleName: string;
  elements: FakeElement[];
  settings: FakeSettings[];
  stateNumber: number;
  selection?: [Subject | null, Subject | null];
}

/** A project as saved: the vehicle as it was then, and the visual definition document it carries. */
export interface FakeSavedProject {
  vehicle: FakeVehicle;
  visualGeometry: unknown;
}

type Refused = { refused: { subject: unknown; property: unknown; message: string; message_zh: null } };

/** The service's rule for a project name, which the interface never applies: it shows the refusal. */
const projectName = /^[A-Za-z0-9._-]+$/;

function negativeNumbers(value: unknown): boolean {
  if (typeof value === 'number') return value < 0;
  if (Array.isArray(value)) return value.some(negativeNumbers);
  return typeof value === 'object' && value !== null && Object.values(value).some(negativeNumbers);
}

const identity = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/** A rotation property's value aligned with the frame it is stated in. */
const aligned = { matrix_rows: identity, roll_pitch_yaw_radians: [0, 0, 0] };

/** The rotation three angles give, as the service holds and reads it back. */
function heldRotation([roll, pitch, yaw]: readonly number[]): { matrix_rows: number[][]; roll_pitch_yaw_radians: number[] } {
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(roll!), Math.sin(roll!), Math.cos(pitch!), Math.sin(pitch!), Math.cos(yaw!), Math.sin(yaw!)];
  const rows = [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
  const readPitch = Math.asin(Math.max(-1, Math.min(1, -rows[2]![0]!)));
  // Where pitch is a quarter turn, roll and yaw turn about the same axis: yaw is 0 and roll carries the rest.
  const quarterTurn = Math.abs(Math.cos(readPitch)) < 1e-12;
  const readRoll = quarterTurn ? Math.atan2(-rows[1]![2]!, rows[1]![1]!) : Math.atan2(rows[2]![1]!, rows[2]![2]!);
  const readYaw = quarterTurn ? 0 : Math.atan2(rows[1]![0]!, rows[0]![0]!);
  return { matrix_rows: rows, roll_pitch_yaw_radians: [readRoll, readPitch, readYaw] };
}

/** What the record holds for a value given: a rotation as its angles give it, anything else as it is. */
function heldValue(property: FakePropertyDescription, given: unknown): unknown {
  return property.value_kind === 'rotation' ? heldRotation((given as { roll_pitch_yaw_radians: number[] }).roll_pitch_yaw_radians) : structuredClone(given);
}

/** The value a new element holds for a property it is not given. */
function defaultValue(property: FakePropertyDescription): unknown {
  switch (property.value_kind) {
    case 'number':
      return 0;
    case 'vector3':
      return [0, 0, 0];
    case 'rotation':
      return aligned;
    case 'token':
      return property.choices![0];
    case 'saturated_piecewise_linear_damper_curve':
      return [];
    default:
      return null;
  }
}

/** A description as the service states it: every field it has, a section of null included. */
export function fakeTitle(name: string): FakeTitle {
  return { en: `Label for ${name}`, zh: `标签（${name}）` };
}

function propertyDescriber(elements: Element[]) {
  return (property: FakePropertyDescription) => {
    const titles = (names: string[]) => Object.fromEntries(names.map((name) => [name, fakeTitle(name)]));
    const kinds = property.referenced_kinds;
    return {
      ...property,
      title: fakeTitle(property.name),
      section: property.section ?? null,
      ...(kinds && { candidates: elements.filter((element) => kinds.includes(element.kind)).map(({ kind, name }) => ({ kind, name })) }),
      ...(property.choices && { choice_titles: titles(property.choices) }),
      ...(property.row_fields && { row_field_titles: titles(property.row_fields) }),
    };
  };
}

export const described = propertyDescriber([]);

export class FakeVehicleModelingService {
  readonly log: { command: string; commandArguments: Record<string, unknown> }[] = [];
  /** The projects of the folder, by name. */
  readonly savedProjects = new Map<string, FakeSavedProject>();
  /** Whether saving into the folder succeeds; a folder that cannot be written refuses every save. */
  projectsDirectoryWritable = true;
  private readonly vehicles: ReadonlyMap<string, FakeVehicle>;
  private readonly visualGeometries: ReadonlyMap<string, unknown>;
  private readonly projectsDirectory: string;
  /** Templates by the path of their project file. */
  private readonly templates: ReadonlyMap<string, FakeSavedProject>;
  /** The open vehicle's kinds and drawings; null while nothing is open. */
  private vehicle: FakeVehicle | null = null;
  private vehicleName = '';
  private elements: FakeElement[] = [];
  private settings: FakeSettings[] = [];
  private stateNumber = 0;
  private stateNumbersGiven = 0;
  /** The state last saved or, before any save, opened. */
  private savedStateNumber = 0;
  private visualGeometry: unknown = null;
  private projectFile: { directory: string; name: string } | null = null;
  private revision = 0;
  private undoSteps: ProjectState[] = [];
  private redoSteps: ProjectState[] = [];
  private preview: Record<string, unknown> | null = null;

  /**
   * Vehicles by the vehicle_definition_path that opens them, visual definition
   * documents by the visual_definition_path that reads them, the one folder of
   * projects, and templates by the path of their project file,
   * <directory>/<name>.vehicle_project.json.
   */
  constructor(
    vehicles: Record<string, FakeVehicle>,
    options: { visualGeometries?: Record<string, unknown>; projectsDirectory?: string; templates?: Record<string, FakeSavedProject> } = {},
  ) {
    this.vehicles = new Map(Object.entries(vehicles));
    this.visualGeometries = new Map(Object.entries(options.visualGeometries ?? {}));
    this.projectsDirectory = options.projectsDirectory ?? '/fake/projects';
    this.templates = new Map(Object.entries(options.templates ?? {}));
  }

  readonly send: SendCommand = async (command, commandArguments = {}) => {
    this.log.push({ command, commandArguments: structuredClone({ ...commandArguments }) });
    await Promise.resolve();
    return readAnswer(this.answer(command, commandArguments));
  };

  private accepted(result: unknown): unknown {
    if (this.vehicle === null) {
      return { ok: true, revision: null, can_undo: null, can_redo: null, has_unsaved_changes: null, result };
    }
    return {
      ok: true,
      revision: this.revision,
      can_undo: this.undoSteps.length > 0,
      can_redo: this.redoSteps.length > 0,
      has_unsaved_changes: this.stateNumber !== this.savedStateNumber,
      result,
    };
  }

  /** Makes the given project the open one: revision 0, no history, no preview, nothing unsaved. */
  private openProject(vehicle: FakeVehicle, visualGeometry: unknown, projectFile: { directory: string; name: string } | null): void {
    this.vehicle = structuredClone(vehicle);
    this.vehicleName = vehicle.vehicleName;
    this.elements = structuredClone(vehicle.elements);
    this.settings = structuredClone(vehicle.settings);
    this.visualGeometry = structuredClone(visualGeometry);
    this.projectFile = projectFile;
    this.stateNumber = ++this.stateNumbersGiven;
    this.savedStateNumber = this.stateNumber;
    this.revision = 0;
    this.undoSteps = [];
    this.redoSteps = [];
    this.preview = null;
  }

  /** Writes the open project as the named one; the caller has checked the folder and the name. */
  private saveProject(name: string, vehicleName: string): void {
    const vehicle = { ...this.vehicle!, vehicleName, elements: this.elements, settings: this.settings };
    this.savedProjects.set(name, structuredClone({ vehicle, visualGeometry: this.visualGeometry }));
  }

  private refused(message: string, subject: Subject | null = null, property: unknown = null): Refused {
    return { refused: { subject, property, message, message_zh: null } };
  }

  private kindOf(kind: string): FakeKind | undefined {
    return this.vehicle?.kinds.find((each) => each.kind === kind);
  }

  private find(element: Element | undefined): FakeElement | undefined {
    return this.elements.find((candidate) => candidate.kind === element?.kind && candidate.name === element?.name);
  }

  /** The elements kind by kind in the described order, each kind in the order its elements were added. */
  private outline(): FakeElement[] {
    const order = this.vehicle!.kinds.map((each) => each.kind);
    return [...this.elements].sort((a, b) => order.indexOf(a.kind) - order.indexOf(b.kind));
  }

  /** A settings value as it is read: the identity's text is the vehicle's name, which only Save as sets. */
  private settingsValue(settings: FakeSettings, property: string): unknown {
    return settings.word === 'setting_identity' ? this.vehicleName : (settings.values[property] ?? null);
  }

  /** Whether the value fits the property, or why not. */
  private judge(property: FakePropertyDescription, value: unknown): string | null {
    switch (property.value_kind) {
      case 'number':
        return typeof value === 'number' ? null : `'${property.name}' holds a number`;
      case 'vector3':
        return Array.isArray(value) && value.length === 3 && value.every((entry) => typeof entry === 'number') ? null : `'${property.name}' holds three numbers`;
      case 'element_name':
        return typeof value === 'string' && value !== '' ? null : 'a name is not empty';
      case 'token':
        return property.choices!.includes(value as string) ? null : `'${String(value)}' is not one of ${property.choices!.join(', ')}`;
      case 'element_reference':
        if (value === null) return property.optional === true ? null : `'${property.name}' must name an element`;
        return this.elements.some((each) => property.referenced_kinds!.includes(each.kind) && each.name === value)
          ? null
          : `no ${property.referenced_kinds!.join(' or ')} is named '${String(value)}'`;
      case 'saturated_piecewise_linear_damper_curve':
        return Array.isArray(value) && value.every((row) => property.row_fields!.every((rowField) => typeof (row as Record<string, unknown>)[rowField] === 'number'))
          ? null
          : `'${property.name}' holds rows of ${property.row_fields!.join(' and ')}`;
      case 'rotation': {
        const angles = (value as { roll_pitch_yaw_radians?: unknown } | null)?.roll_pitch_yaw_radians;
        const byAnglesAlone = typeof value === 'object' && value !== null && Object.keys(value).length === 1;
        return byAnglesAlone && Array.isArray(angles) && angles.length === 3 && angles.every((angle) => typeof angle === 'number' && Number.isFinite(angle))
          ? null
          : `'${property.name}' takes three finite angles in radians`;
      }
      default:
        return `'${property.name}' cannot be set`;
    }
  }

  private nameTaken(kind: string, name: string): boolean {
    return this.elements.some((each) => each.kind === kind && each.name === name);
  }

  /** The element and everything that refers to it, directly or through another, in outline order. */
  private removalOf(element: FakeElement): FakeElement[] {
    const removed = new Set<FakeElement>([element]);
    let grown = true;
    while (grown) {
      grown = false;
      for (const candidate of this.elements) {
        if (removed.has(candidate)) continue;
        const refers = this.kindOf(candidate.kind)!.properties.some(
          (property) =>
            property.value_kind === 'element_reference' &&
            [...removed].some((target) => property.referenced_kinds!.includes(target.kind) && candidate.values[property.name] === target.name),
        );
        if (refers) {
          removed.add(candidate);
          grown = true;
        }
      }
    }
    return this.outline().filter((each) => removed.has(each));
  }

  private projectState(selection?: ProjectState['selection']): ProjectState {
    return structuredClone({ vehicleName: this.vehicleName, elements: this.elements, settings: this.settings, stateNumber: this.stateNumber, selection });
  }

  private edit(change: () => void, selection?: ProjectState['selection']): void {
    this.undoSteps.push(this.projectState(selection));
    this.redoSteps = [];
    change();
    this.stateNumber = ++this.stateNumbersGiven;
    this.revision += 1;
  }

  private answer(command: string, commandArguments: Record<string, unknown>): unknown {
    const outcome = this.outcome(command, commandArguments);
    if (typeof outcome === 'object' && outcome !== null && 'refused' in outcome) {
      return { ok: false, error: (outcome as Refused).refused };
    }
    return outcome;
  }

  /** Why the folder cannot be read, or null. */
  private unreadableDirectory(directory: unknown): string | null {
    return directory === this.projectsDirectory ? null : `cannot read the folder '${String(directory)}'`;
  }

  /** The open-anywhere commands: the session, the folder, and the three opens. Null for every other command. */
  private sessionOutcome(command: string, commandArguments: Record<string, unknown>): unknown {
    switch (command) {
      case 'get_session':
        return this.accepted(this.vehicle === null ? { open: false } : { open: true, vehicle_project_file: this.projectFile });
      case 'get_job':
        return this.accepted({ job: null });
      case 'list_vehicle_projects': {
        const unreadable = this.unreadableDirectory(commandArguments['directory']);
        return unreadable !== null ? this.refused(unreadable) : this.accepted({ vehicle_projects: [...this.savedProjects.keys()].sort() });
      }
      case 'open_vehicle': {
        const path = String(commandArguments['vehicle_definition_path']);
        const opened = this.vehicles.get(path);
        if (opened === undefined) return this.refused(`cannot read '${path}'`);
        if (!('visual_definition_path' in commandArguments)) return this.refused('visual_definition_path is missing');
        const visualPath = commandArguments['visual_definition_path'];
        const visualGeometry = visualPath === null ? null : this.visualGeometries.get(String(visualPath));
        if (visualGeometry === undefined) return this.refused(`cannot read '${String(visualPath)}'`);
        this.openProject(opened, visualGeometry, null);
        return this.accepted({});
      }
      case 'open_vehicle_project': {
        const directory = String(commandArguments['directory']);
        const name = String(commandArguments['name']);
        const unreadable = this.unreadableDirectory(directory);
        const saved = this.savedProjects.get(name);
        if (unreadable !== null) return this.refused(unreadable);
        if (saved === undefined) return this.refused(`the folder holds no project named '${name}'`);
        this.openProject(saved.vehicle, saved.visualGeometry, { directory, name });
        return this.accepted({});
      }
      case 'new_project_from_template': {
        const path = `${String(commandArguments['directory'])}/${String(commandArguments['name'])}.vehicle_project.json`;
        const template = this.templates.get(path);
        if (template === undefined) return this.refused(`cannot read '${path}'`);
        this.openProject(template.vehicle, template.visualGeometry, null);
        return this.accepted({});
      }
      default:
        return null;
    }
  }

  private outcome(command: string, commandArguments: Record<string, unknown>): unknown {
    const sessionOutcome = this.sessionOutcome(command, commandArguments);
    if (sessionOutcome !== null) return sessionOutcome;
    if (this.vehicle === null) return this.refused('no vehicle is open; send open_vehicle first');
    switch (command) {
      case 'save_vehicle_project': {
        if (this.projectFile === null) return this.refused('the session has no project file; save it as a project first');
        if (!this.projectsDirectoryWritable) return this.refused(`cannot write into the folder '${this.projectFile.directory}'`);
        this.saveProject(this.projectFile.name, this.vehicleName);
        this.savedStateNumber = this.stateNumber;
        return this.accepted({});
      }
      case 'save_vehicle_project_as': {
        const directory = String(commandArguments['directory']);
        const name = String(commandArguments['name']);
        const unreadable = this.unreadableDirectory(directory);
        if (unreadable !== null) return this.refused(unreadable);
        if (!projectName.test(name)) return this.refused(`'${name}' is not a project name: use only letters, digits, '.', '_' and '-'`);
        if (!this.projectsDirectoryWritable) return this.refused(`cannot write into the folder '${directory}'`);
        // Written first; only then does the session's project take the name. The name is the document's identity,
        // not an edit: it changes in every state undo and redo hold, with one revision and no undo step.
        this.saveProject(name, name);
        if (this.vehicleName !== name) {
          for (const state of [...this.undoSteps, ...this.redoSteps]) state.vehicleName = name;
          this.vehicleName = name;
          this.revision += 1;
        }
        this.projectFile = { directory, name };
        this.savedStateNumber = this.stateNumber;
        return this.accepted({});
      }
      case 'get_visual_geometry':
        return this.accepted(this.visualGeometry ?? { parts: [], wheel_sections: [], problems: [] });
      case 'describe_element_kinds': {
        const elements = this.outline();
        const describe = propertyDescriber(elements);
        const parents = elements.filter((each) => this.isBody(each)).flatMap((body) => this.framesOn(body))
          .map(({ kind, name }) => ({ kind, name }));
        return this.accepted({
          element_kinds: this.vehicle.kinds.map((kind) => ({
            ...kind, properties: kind.properties.map(describe),
            attachment: kind.attachment ? { ...kind.attachment, frames_it_can_be_held_at: parents } : null,
          })),
        });
      }
      case 'get_outline':
        return this.accepted({
          vehicle_name: this.vehicleName,
          elements: this.outline().map(({ kind, name }) => ({ kind, name })),
          element_groups: [],
          contact_record_present: true,
        });
      case 'get_model_tree':
        return this.accepted({ nodes: this.modelTree() });
      case 'get_properties':
        return this.properties(commandArguments['subject'] as Subject | undefined);
      case 'set_property':
        return this.setProperty(commandArguments['subject'] as Subject | undefined, String(commandArguments['property']), commandArguments['value']);
      case 'add_element':
        return this.addElement(commandArguments);
      case 'set_attachment':
        return this.setAttachment(commandArguments['body'] as Element | undefined, commandArguments['attachment']);
      case 'get_removal_consequences':
      case 'remove_element': {
        const target = commandArguments['element'] as Element | undefined;
        const element = this.find(target);
        const subject = target === undefined ? null : { element: target };
        if (element === undefined) return this.refused(`no element named '${target?.name}'`, subject);
        const removed = this.removalOf(element);
        if (command === 'remove_element') this.edit(() => {
          this.elements = this.elements.filter((each) => !removed.includes(each));
        }, [null, subject]);
        return this.accepted({ removed_elements: removed.map(({ kind, name }) => ({ kind, name })) });
      }
      case 'undo':
      case 'redo': {
        const [from, to] = command === 'undo' ? [this.undoSteps, this.redoSteps] : [this.redoSteps, this.undoSteps];
        const restored = from.pop();
        if (restored === undefined) return this.refused(`there is no step to ${command}`);
        const selection = restored.selection;
        to.push(this.projectState(selection && [selection[1], selection[0]]));
        ({ vehicleName: this.vehicleName, elements: this.elements, settings: this.settings, stateNumber: this.stateNumber } = restored);
        this.revision += 1;
        return this.accepted(selection && isDeepStrictEqual(commandArguments.subject ?? null, selection[0])
          ? { subject: selection[1] } : {});
      }
      case 'check': {
        const isRotation = (kind: string, property: string): boolean => this.kindOf(kind)!.properties.some((each) => each.name === property && each.value_kind === 'rotation');
        const refusals = this.elements.flatMap((each) =>
          Object.entries(each.values)
            .filter(([property, value]) => !isRotation(each.kind, property) && negativeNumbers(value))
            .map(([property]) => ({ subject: { element: { kind: each.kind, name: each.name } }, property, message: `${each.name}: ${property} is negative`, message_zh: null })),
        );
        if (refusals.length === 0) this.preview = { project_revision: this.revision, grid_frame: null, path_frames: [], path_extension_lengths_meters: [0, 0], section_frames: [], swept_sections: [], ...this.drawingsOfElements() };
        return this.accepted({ passed: refusals.length === 0, refusals, warnings: [], coverage_statements: ['It covers nothing.'] });
      }
      case 'get_preview':
        return this.accepted({ preview: this.preview });
      default:
        return this.refused(`'${command}' is not a command`);
    }
  }

  private properties(subject: Subject | undefined): unknown {
    const describe = propertyDescriber(this.elements);
    if (subject !== undefined && 'settings' in subject) {
      const settings = this.settings.find((each) => each.word === subject.settings);
      if (settings === undefined) return this.refused(`there are no settings '${subject.settings}'`, subject);
      return this.accepted({
        can_remove: false,
        properties: settings.properties.map((property) => ({ ...describe(property), value: this.settingsValue(settings, property.name) })),
        attachment: null,
      });
    }
    const element = this.find(subject?.element);
    if (element === undefined) return this.refused(`no element named '${subject?.element.name}'`, subject ?? null);
    const properties = this.kindOf(element.kind)!.properties.map((property) => {
      const value = property.value_kind === 'element_name' ? element.name : (element.values[property.name] ?? null);
      return { ...describe(property), editable: property.editable && (value !== null || property.value_kind === 'element_reference'), value };
    });
    return this.accepted({ properties, can_remove: true, attachment: this.isBody(element) ? this.attachmentOf(element) : null });
  }

  /** The kind whose elements are attached, and how. */
  private attachedKind(): FakeKind & { attachment: FakeAttachmentDescription } {
    return this.vehicle!.kinds.find((each) => each.attachment !== undefined) as FakeKind & { attachment: FakeAttachmentDescription };
  }

  private isBody(element: { kind: string }): boolean {
    return element.kind === this.attachedKind().kind;
  }

  private isJoint(element: { kind: string }): boolean {
    return this.attachedKind().attachment.joint_kinds.includes(element.kind);
  }

  /** The body and its frames, which a joint's end on it may name. */
  private framesOn(body: { name: string }): FakeElement[] {
    return this.outline().filter((each) => (this.isBody(each) && each.name === body.name) || (each.kind === 'kind_frame' && each.values['body_ref'] === body.name));
  }

  /** The body a frame is on: a body's own name is its frame, and a fixed frame is on the body it names. */
  private bodyOf(frameName: unknown): FakeElement | undefined {
    const body = this.elements.find((each) => this.isBody(each) && each.name === frameName);
    if (body !== undefined) return body;
    const frame = this.elements.find((each) => each.kind === 'kind_frame' && each.name === frameName);
    return frame === undefined ? undefined : this.elements.find((each) => this.isBody(each) && each.name === frame.values['body_ref']);
  }

  /** The joints whose two ends are on two different bodies, with those bodies. */
  private relatingJoints(): { joint: FakeElement; bodies: [FakeElement, FakeElement] }[] {
    const { body_end_property: bodyEnd, other_end_property: otherEnd } = this.attachedKind().attachment;
    return this.elements
      .filter((each) => this.isJoint(each))
      .flatMap((joint) => {
        const held = this.bodyOf(joint.values[bodyEnd]);
        const holding = this.bodyOf(joint.values[otherEnd]);
        return held !== undefined && holding !== undefined && held !== holding ? [{ joint, bodies: [held, holding] as [FakeElement, FakeElement] }] : [];
      });
  }

  /** The bodies a body reaches through the relating joints, itself included, leaving one joint out. */
  private reachedFrom(body: FakeElement, leftOut: FakeElement | null): Set<FakeElement> {
    const reached = new Set([body]);
    const relating = this.relatingJoints().filter((each) => each.joint !== leftOut);
    for (let grown = true; grown; ) {
      grown = false;
      for (const { bodies } of relating) {
        if (reached.has(bodies[0]) !== reached.has(bodies[1])) {
          bodies.forEach((each) => reached.add(each));
          grown = true;
        }
      }
    }
    return reached;
  }

  /** How a body is held, from the records alone and whatever a check would say: group by group. */
  private holding(body: FakeElement): Holding {
    const group = this.reachedFrom(body, null);
    const relating = this.relatingJoints().filter((each) => group.has(each.bodies[0]));
    if (relating.length >= group.size) return { state: 'loop', joint: null };
    const free = [...group].filter((each) => each.free === true);
    if (free.length > 1) return { state: 'several_free', joint: null };
    if (free.length === 0) return { state: 'unattached', joint: null };
    if (free[0] === body) return { state: 'free', joint: null };
    const onTheWay = relating.find(({ joint, bodies }) => bodies.includes(body) && !this.reachedFrom(body, joint).has(free[0]!))!;
    return { state: 'hangs', joint: onTheWay.joint };
  }

  /** A body's attachment as get_properties states it, in made-up words. */
  private attachmentOf(body: FakeElement) {
    const { state, joint } = this.holding(body);
    const reference = ({ kind, name }: FakeElement): Element => ({ kind, name });
    const reached = this.reachedFrom(body, joint);
    const words: Record<Holding['state'], { summary: FakeTitle; note: FakeTitle | null }> = {
      free: { summary: { en: 'Made-up loose in the world', zh: '虚构自由' }, note: null },
      hangs: { summary: { en: 'Made-up hanging', zh: '虚构挂着' }, note: null },
      unattached: { summary: { en: 'Made-up unattached', zh: '虚构未接入' }, note: { en: 'Made-up neither free nor held', zh: '虚构既不自由也未被挂接' } },
      loop: { summary: { en: 'Made-up unclear', zh: '虚构不明' }, note: { en: 'Made-up loop', zh: '虚构成环' } },
      several_free: { summary: { en: 'Made-up unclear', zh: '虚构不明' }, note: { en: 'Made-up several free', zh: '虚构多个自由' } },
    };
    return {
      ...words[state],
      joint: joint === null ? null : reference(joint),
      held_at: joint === null ? null : reference(this.heldAt(body, joint)),
      can_become_free: state === 'hangs' || state === 'unattached',
      can_take_joint: state === 'free' || state === 'hangs' || state === 'unattached',
      frames_on_body: this.framesOn(body).map(reference),
      frames_it_can_be_held_at: this.outline()
        .filter((each) => this.isBody(each) && !reached.has(each))
        .flatMap((each) => this.framesOn(each))
        .map(reference),
    };
  }

  /** The frame at the joint's end that is not on the body, whichever end of the record that is: a body, or else a fixed frame. */
  private heldAt(body: FakeElement, joint: FakeElement): FakeElement {
    const { body_end_property: bodyEnd, other_end_property: otherEnd } = this.attachedKind().attachment;
    const other = this.bodyOf(joint.values[bodyEnd]) === body ? joint.values[otherEnd] : joint.values[bodyEnd];
    return (this.elements.find((each) => this.isBody(each) && each.name === other) ?? this.elements.find((each) => each.kind === 'kind_frame' && each.name === other))!;
  }

  /** The elements with a reference to the element, with the reference. */
  private referencesTo(element: FakeElement): { element: FakeElement; property: FakePropertyDescription }[] {
    return this.elements.flatMap((each) =>
      this.kindOf(each.kind)!
        .properties.filter((property) => property.value_kind === 'element_reference' && property.referenced_kinds!.includes(element.kind) && each.values[property.name] === element.name)
        .map((property) => ({ element: each, property })),
    );
  }

  /**
   * A new element's values from what it is given, or why they are refused,
   * about the subject given: the name and every property as add_element reads
   * them. The properties left out are not given and not required; a name may
   * be one the replaced element has.
   */
  private newElementValues(
    kind: FakeKind,
    name: unknown,
    given: Record<string, unknown>,
    subject: Subject,
    leftOut: readonly string[],
    replaced: FakeElement | null,
  ): { values: Record<string, unknown> } | Refused {
    const nameProperty = kind.properties.find((property) => property.value_kind === 'element_name')!.name;
    if (typeof name !== 'string' || name === '') return this.refused('a name is not empty', subject, nameProperty);
    if (this.nameTaken(kind.kind, name) && !(replaced?.kind === kind.kind && replaced.name === name)) return this.refused(`the name '${name}' is taken`, subject, nameProperty);
    for (const [propertyName, value] of Object.entries(given)) {
      const property = kind.properties.find((candidate) => candidate.name === propertyName);
      if (property === undefined || !property.editable || leftOut.includes(propertyName)) return this.refused(`'${propertyName}' cannot be given`, subject, propertyName);
      const wrong = this.judge(property, value);
      if (wrong !== null) return this.refused(wrong, subject, propertyName);
    }
    const missing = kind.properties.find(
      (property) => property.value_kind === 'element_reference' && property.optional !== true && !leftOut.includes(property.name) && !(property.name in given),
    );
    if (missing !== undefined) return this.refused(`'${missing.name}' must name an element`, subject, missing.name);
    const defaults = Object.fromEntries(kind.properties.filter((property) => property.value_kind !== 'element_name').map((property) => [property.name, defaultValue(property)]));
    const held = Object.fromEntries(Object.entries(given).map(([propertyName, value]) => [propertyName, heldValue(kind.properties.find((each) => each.name === propertyName)!, value)]));
    return { values: { ...defaults, ...held } };
  }

  /**
   * The joint a body is to take, from the attachment asked for, or why it is
   * refused: about the joint, with the property at fault, or about the body.
   * A new body's end is the body itself and is not given; an existing body's
   * end names it or one of its frames, and its other end a frame it does not
   * reach once the joint it hangs on is taken away.
   */
  private jointToTake(asked: unknown, body: FakeElement, bodyIsNew: boolean, hungOn: FakeElement | null): { joint: FakeElement } | Refused {
    const { joint_kinds: jointKinds, body_end_property: bodyEnd, other_end_property: otherEnd } = this.attachedKind().attachment;
    const joint = (asked as { joint?: { kind?: unknown; name?: unknown; properties?: unknown } } | null)?.joint;
    const kind = this.kindOf(String(joint?.kind));
    if (joint === undefined || kind === undefined || !jointKinds.includes(kind.kind)) {
      return this.refused(`a body moves freely or is attached by one of ${jointKinds.join(', ')}`, { element: { kind: body.kind, name: body.name } });
    }
    const subject = { element: { kind: kind.kind, name: String(joint.name) } };
    const read = this.newElementValues(kind, joint.name, (joint.properties ?? {}) as Record<string, unknown>, subject, bodyIsNew ? [bodyEnd] : [], hungOn);
    if ('refused' in read) return read;
    const values = bodyIsNew ? { ...read.values, [bodyEnd]: body.name } : read.values;
    if (!bodyIsNew) {
      if (!this.framesOn(body).some((each) => each.name === values[bodyEnd])) return this.refused(`'${String(values[bodyEnd])}' is not on '${body.name}'`, subject, bodyEnd);
      const heldAt = this.attachmentOf(body).frames_it_can_be_held_at;
      if (!heldAt.some((each) => each.name === values[otherEnd])) return this.refused(`holding '${body.name}' at '${String(values[otherEnd])}' would close a loop`, subject, otherEnd);
    }
    return { joint: { kind: kind.kind, name: joint.name as string, values } };
  }

  private addElement(commandArguments: Record<string, unknown>): unknown {
    const kind = this.kindOf(String(commandArguments['kind']));
    const name = commandArguments['name'];
    const created = { element: { kind: String(commandArguments['kind']), name: String(name) } };
    if (kind === undefined) return this.refused(`'${String(commandArguments['kind'])}' is not an element kind`, created);
    if (this.isJoint(kind)) return this.refused('a joint is made by stating how a body is attached', created);
    const attachment = commandArguments['attachment'];
    if (kind.attachment === undefined && attachment !== undefined) return this.refused('only a rigid body is attached', created);
    if (kind.attachment !== undefined && attachment === undefined) return this.refused('a rigid body is created with how it is attached', created);
    const given = commandArguments['properties'] as Record<string, unknown>;
    const read = this.newElementValues(kind, name, given, created, [], null);
    if ('refused' in read) return read;
    const element: FakeElement = { kind: kind.kind, name: name as string, values: read.values };
    if (kind.attachment === undefined) {
      this.edit(() => this.elements.push(element));
      return this.accepted({ element: created.element });
    }
    if ((attachment as { free?: unknown }).free === true) {
      this.edit(() => this.elements.push({ ...element, free: true }));
      return this.accepted({ element: created.element });
    }
    const freeOnly = kind.attachment.free_only_properties;
    const givenFreeOnly = freeOnly.find((property) => property in given);
    if (givenFreeOnly !== undefined) return this.refused(`only a body that moves freely has '${givenFreeOnly}'`, created, givenFreeOnly);
    for (const property of freeOnly) delete element.values[property];
    const taken = this.jointToTake(attachment, element, true, null);
    if ('refused' in taken) return taken;
    this.edit(() => this.elements.push(element, taken.joint));
    return this.accepted({ element: created.element });
  }

  private setAttachment(target: Element | undefined, asked: unknown): unknown {
    const body = this.find(target);
    const subject = target === undefined ? null : { element: target };
    if (body === undefined || !this.isBody(body)) return this.refused(`no rigid body is named '${target?.name}'`, subject);
    const { joint: hungOn } = this.holding(body);
    const now = this.attachmentOf(body);
    const freeOnly = this.attachedKind().attachment.free_only_properties;
    if ((asked as { free?: unknown } | null)?.free === true) {
      if (!now.can_become_free) return this.refused(`'${body.name}' cannot become free`, subject);
      const naming = hungOn === null ? [] : this.referencesTo(hungOn);
      if (naming.length > 0) {
        return this.refused(`${naming.map(({ element }) => `'${element.name}'`).join(', ')} names '${hungOn!.name}': remove the joint with what names it`, subject);
      }
      const bodyKind = this.kindOf(body.kind)!;
      this.edit(() => {
        this.elements = this.elements.filter((each) => each !== hungOn);
        body.free = true;
        for (const property of bodyKind.properties.filter((each) => freeOnly.includes(each.name))) body.values[property.name] = defaultValue(property);
      });
      return this.accepted({ joint: null });
    }
    if (!now.can_take_joint) return this.refused(`'${body.name}' cannot take a joint`, subject);
    const taken = this.jointToTake(asked, body, false, hungOn);
    if ('refused' in taken) return taken;
    const references = hungOn === null ? [] : this.referencesTo(hungOn);
    const stuck = references.find(({ property }) => !property.referenced_kinds!.includes(taken.joint.kind));
    if (stuck !== undefined) return this.refused(`'${stuck.element.name}' names '${hungOn!.name}' and cannot name a ${taken.joint.kind}`, subject);
    this.edit(() => {
      this.elements = this.elements.filter((each) => each !== hungOn);
      for (const { element, property } of references) element.values[property.name] = taken.joint.name;
      this.elements.push(taken.joint);
      if (body.free === true) {
        body.free = false;
        for (const property of freeOnly) delete body.values[property];
      }
    });
    return this.accepted({ joint: { kind: taken.joint.kind, name: taken.joint.name } });
  }

  private setProperty(subject: Subject | undefined, name: string, value: unknown): unknown {
    if (subject !== undefined && 'settings' in subject) {
      const settings = this.settings.find((each) => each.word === subject.settings);
      const property = settings?.properties.find((candidate) => candidate.name === name);
      if (settings === undefined || property === undefined) return this.refused(`'${name}' cannot be set`, subject, name);
      if (!property.editable) return this.refused(`'${name}' is read-only`, subject, name);
      const wrong = this.judge(property, value);
      if (wrong !== null) return this.refused(wrong, subject, name);
      this.edit(() => (this.settings.find((each) => each.word === settings.word)!.values[name] = heldValue(property, value)));
      return this.accepted({ subject });
    }
    const element = this.find(subject?.element);
    const property = element === undefined ? undefined : this.kindOf(element.kind)!.properties.find((candidate) => candidate.name === name);
    if (element === undefined || property === undefined || !property.editable) return this.refused(`'${name}' cannot be set`, subject ?? null, name);
    if (this.isBody(element) && element.free !== true && this.attachedKind().attachment.free_only_properties.includes(name)) {
      return this.refused(`'${element.name}' moves with a joint and has no '${name}'`, subject!, name);
    }
    const wrong = this.judge(property, value);
    if (wrong !== null) return this.refused(wrong, subject!, name);
    if (property.value_kind === 'element_name' && value !== element.name && this.nameTaken(element.kind, value as string)) {
      return this.refused(`the name '${String(value)}' is taken`, subject!, name);
    }
    const renamed = property.value_kind === 'element_name' ? { element: { kind: element.kind, name: value as string } } : null;
    this.edit(() => {
      const edited = this.find(element)!;
      if (property.value_kind !== 'element_name') {
        edited.values[name] = heldValue(property, value);
        return;
      }
      for (const other of this.elements) {
        for (const reference of this.kindOf(other.kind)!.properties) {
          if (reference.value_kind === 'element_reference' && reference.referenced_kinds!.includes(edited.kind) && other.values[reference.name] === edited.name) {
            other.values[reference.name] = value;
          }
        }
      }
      edited.name = value as string;
    }, renamed && subject ? [renamed, subject] : undefined);
    return this.accepted({ subject: renamed ?? subject });
  }

  /**
   * The model tree made from the records: what belongs to an element hangs
   * under it, a type is a tag of one list, and one whose owner the project
   * does not have is listed under "owner not found" in its domain. A body's
   * row says what is the matter with how it is attached; the joints' "+"
   * attaches the free bodies that can take a joint and the unattached ones.
   */
  private modelTree(): FakeTreeNode[] {
    const outline = this.outline();
    const of = (kind: string): FakeElement[] => outline.filter((each) => each.kind === kind);
    const offer = (kind: string, fixed: Record<string, unknown> = {}) => ({ kind, fixed_properties: fixed });
    const row = (element: FakeElement, children: FakeTreeNode[] = [], more: Partial<FakeTreeNode> = {}): FakeTreeNode => ({
      key: `element/${element.kind}/${element.name}`,
      title: null,
      subject: { element: { kind: element.kind, name: element.name } },
      provided: true,
      note: null,
      creates: [],
      actions: [],
      attaches: [],
      children,
      ...more,
    });
    const group = (key: string, title: FakeTitle, children: FakeTreeNode[], more: Partial<FakeTreeNode> = {}): FakeTreeNode => ({
      key,
      title,
      subject: null,
      provided: true,
      note: null,
      creates: [],
      actions: [],
      attaches: [],
      children,
      ...more,
    });
    const settingsRow = (word: string, title: FakeTitle): FakeTreeNode => ({
      key: `settings/${word}`,
      title,
      subject: { settings: word },
      provided: true,
      note: null,
      creates: [],
      actions: [],
      attaches: [],
      children: [],
    });
    const notProvided = (key: string, title: FakeTitle): FakeTreeNode => ({
      key,
      title,
      subject: null,
      provided: false,
      note: { en: 'Comes later.', zh: '以后提供。' },
      creates: [],
      actions: [],
      attaches: [],
      children: [],
    });
    const ownerNotFound = (key: string, children: FakeTreeNode[]): FakeTreeNode[] => (children.length === 0 ? [] : [group(key, { en: 'Owner not found', zh: '归属未解析' }, children)]);
    const bodies = of('kind_body');
    const frames = of('kind_frame');
    const carriers = of('kind_carrier');
    const interfaces = of('kind_interface');
    const owned = (element: FakeElement, reference: string, owners: FakeElement[]): boolean => owners.some((owner) => owner.name === element.values[reference]);
    const attachable = bodies.filter((body) => {
      const attachment = this.attachmentOf(body);
      return attachment.can_take_joint && attachment.joint === null;
    });
    const troubled = (body: FakeElement): FakeTitle | null => (['unattached', 'loop', 'several_free'].includes(this.holding(body).state) ? this.attachmentOf(body).note : null);
    return [
      group('domain/settings', { en: 'Fake settings', zh: '假设置' }, [
        settingsRow('setting_constant', { en: 'A constant', zh: '常量' }),
        settingsRow('setting_identity', { en: 'Identity', zh: '标识' }),
        notProvided('settings/later', { en: 'Later settings', zh: '以后的设置' }),
      ]),
      group(
        'domain/bodies',
        { en: 'Fake bodies', zh: '假刚体' },
        [
          ...bodies.map((body) =>
            row(
              body,
              [
                group(
                  `frames/${body.name}`,
                  { en: 'Frames', zh: '坐标系' },
                  frames.filter((frame) => frame.values['body_ref'] === body.name).map((frame) => row(frame)),
                  { creates: [offer('kind_frame', { body_ref: body.name })] },
                ),
                group(`shapes/${body.name}`, { en: 'Shapes', zh: '形状' }, [], { note: { en: `Stated under ${body.name}`, zh: `以 ${body.name} 为名` } }),
              ],
              { note: troubled(body) },
            ),
          ),
          ...ownerNotFound(
            'frames/owner_not_found',
            frames.filter((frame) => !owned(frame, 'body_ref', bodies)).map((frame) => row(frame)),
          ),
        ],
        { creates: [offer('kind_body')] },
      ),
      group(
        'domain/joints',
        { en: 'Fake joints', zh: '假铰' },
        outline.filter((each) => this.isJoint(each)).map((each) => row(each)),
        { attaches: attachable.map(({ kind, name }) => ({ kind, name })) },
      ),
      group(
        'domain/forces',
        { en: 'Fake forces', zh: '假力' },
        outline.filter((each) => each.kind === 'kind_spring' || each.kind === 'kind_bar').map((each) => row(each)),
        { creates: [offer('kind_spring'), offer('kind_bar')] },
      ),
      notProvided('domain/later', { en: 'Later domain', zh: '以后的域' }),
      group('domain/contact', { en: 'Fake contact', zh: '假接触' }, [
        settingsRow('setting_wheel', { en: 'Wheel-ish', zh: '轮' }),
        group(
          'carriers',
          { en: 'Carriers', zh: '承载体' },
          [
            ...carriers.map((carrier) =>
              row(
                carrier,
                interfaces.filter((each) => each.values['carrier_ref'] === carrier.name).map((each) => row(each)),
                { creates: [offer('kind_interface', { carrier_ref: carrier.name })] },
              ),
            ),
            ...ownerNotFound(
              'carriers/owner_not_found',
              interfaces.filter((each) => !owned(each, 'carrier_ref', carriers)).map((each) => row(each)),
            ),
          ],
          { creates: [offer('kind_carrier')], note: { en: 'What carries the contacts', zh: '承载接触者' } },
        ),
      ]),
    ];
  }

  /** The vehicle's drawings of the elements that exist now; its wheels as large as the wheel settings say. */
  private drawingsOfElements(): Record<string, unknown> {
    const exists = (drawn: unknown): boolean => this.find(drawn as Element) !== undefined;
    const radius = this.settings.find((each) => each.word === 'setting_wheel')?.values['radius_quantity'];
    return Object.fromEntries(
      Object.entries(this.vehicle!.drawings).map(([list, drawings]) => [
        list,
        (drawings as Record<string, unknown>[])
          .filter((drawing) => exists(drawing['element']))
          .map((drawing) => (list === 'wheels' && typeof radius === 'number' ? { ...drawing, nominal_rolling_radius_meters: radius } : drawing)),
      ]),
    );
  }
}

const reference = (name: string, referencedKinds: string[], optional = false): FakePropertyDescription => ({
  name,
  value_kind: 'element_reference',
  editable: true,
  referenced_kinds: referencedKinds,
  optional,
});

const ownName: FakePropertyDescription = { name: 'name', value_kind: 'element_name', editable: true };

/**
 * A vehicle of made-up element kinds, one of them without elements. One body
 * shares its name with a carrier, an element of another kind; a frame and a
 * spring refer to the bodies, and the carrier and its interfaces to the body
 * they turn with. body_a moves freely; body_b hangs on a hinge from body_a's
 * frame, which one of its interfaces names; body_c moves freely. No body is
 * special: any can be removed, and any that moves freely can take a joint.
 * Three rotations: a free body's turn, which a body hanging on a joint does
 * not have, a frame's and a carrier's. body_a's record holds a quaternion
 * not of unit length and the carrier's a matrix that is no rotation; the
 * others are aligned. Its settings: a constant not stated yet, a read-only
 * identity, and wheel settings with a section each.
 */
export function fakeVehicle(): FakeVehicle {
  const ends = [reference('end_parent', ['kind_frame', 'kind_body']), reference('end_child', ['kind_frame', 'kind_body'])];
  return {
    vehicleName: 'FAKE',
    kinds: [
      {
        kind: 'kind_body',
        title: { en: 'Made-up body', zh: '虚构体' },
        properties: [
          ownName,
          { name: 'size_quantity', value_kind: 'number', editable: true, section: { en: 'Size', zh: '大小' } },
          { name: 'offset_quantity', value_kind: 'vector3', component_titles: [], editable: true, section: { en: 'Placing', zh: '摆放' } },
          { name: 'turn_quantity', value_kind: 'rotation', editable: true, section: { en: 'Placing', zh: '摆放' } },
        ],
        attachment: {
          title: { en: 'Made-up holding', zh: '虚构挂接' },
          free_title: { en: 'Made-up loose', zh: '虚构自由' },
          joint_title: { en: 'Made-up joint', zh: '虚构铰' },
          held_at_title: { en: 'Made-up held at', zh: '虚构挂在' },
          joint_kinds: ['kind_hinge', 'kind_weld'],
          body_end_property: 'end_child',
          other_end_property: 'end_parent',
          frames_it_can_be_held_at: [],
          free_only_properties: ['offset_quantity', 'turn_quantity'],
        },
      },
      {
        kind: 'kind_frame',
        title: { en: 'Made-up frame', zh: '虚构坐标系' },
        properties: [ownName, reference('body_ref', ['kind_body']), { name: 'frame_turn', value_kind: 'rotation', editable: true }],
      },
      {
        kind: 'kind_hinge',
        title: { en: 'Made-up hinge', zh: '虚构铰链' },
        properties: [ownName, ...ends, { name: 'axis_quantity', value_kind: 'vector3', component_titles: [], editable: true }],
      },
      {
        kind: 'kind_weld',
        title: { en: 'Made-up weld', zh: '虚构焊' },
        properties: [ownName, ...ends, { name: 'axis_quantity', value_kind: 'number', editable: true }, { name: 'gap_quantity', value_kind: 'number', editable: true }],
      },
      {
        kind: 'kind_spring',
        title: { en: 'Made-up spring', zh: '虚构弹簧' },
        properties: [
          ownName,
          reference('end_a', ['kind_frame', 'kind_body']),
          reference('end_b', ['kind_frame', 'kind_body']),
          { name: 'rate_quantity', value_kind: 'vector3', component_titles: [], editable: true },
          { name: 'axis_choice', value_kind: 'token', editable: true, choices: ['axis_x', 'axis_y', 'axis_z'] },
          { name: 'curve_quantity', value_kind: 'saturated_piecewise_linear_damper_curve', editable: true, row_fields: ['speed', 'push'] },
        ],
      },
      {
        kind: 'kind_bar',
        title: { en: 'Made-up bar', zh: '虚构杆' },
        properties: [ownName, reference('end_a', ['kind_frame', 'kind_body']), reference('end_b', ['kind_frame', 'kind_body'])],
      },
      {
        kind: 'kind_carrier',
        title: { en: 'Made-up carrier', zh: '虚构承载' },
        properties: [ownName, reference('carrier_body', ['kind_body']), { name: 'profile_turn', value_kind: 'rotation', editable: true }],
      },
      {
        kind: 'kind_interface',
        title: { en: 'Made-up interface', zh: '虚构接口' },
        properties: [
          ownName,
          reference('carrier_ref', ['kind_carrier']),
          reference('wheel_body_ref', ['kind_body']),
          reference('hinge_ref', ['kind_hinge'], true),
          { name: 'side', value_kind: 'token', editable: true, choices: ['left', 'right'] },
        ],
      },
    ],
    elements: [
      {
        kind: 'kind_body',
        name: 'body_a',
        values: { size_quantity: 10, offset_quantity: [0, 0, 0], turn_quantity: { matrix_rows: null, roll_pitch_yaw_radians: null } },
        free: true,
      },
      { kind: 'kind_body', name: 'body_b', values: { size_quantity: 4 } },
      { kind: 'kind_frame', name: 'frame_a', values: { body_ref: 'body_a', frame_turn: aligned } },
      { kind: 'kind_hinge', name: 'hinge_b', values: { end_parent: 'frame_a', end_child: 'body_b', axis_quantity: [0, 1, 0] } },
      {
        kind: 'kind_spring',
        name: 'spring_a',
        values: {
          end_a: 'frame_a',
          end_b: 'body_b',
          rate_quantity: [1, 2, 3],
          axis_choice: 'axis_x',
          curve_quantity: [
            { speed: 0, push: 0 },
            { speed: 1, push: 5 },
          ],
        },
      },
      {
        kind: 'kind_carrier',
        name: 'body_b',
        values: {
          carrier_body: 'body_b',
          profile_turn: {
            matrix_rows: [
              [1, 0, 0],
              [0, 1, 0],
              [0, 0, 2],
            ],
            roll_pitch_yaw_radians: null,
          },
        },
      },
      { kind: 'kind_interface', name: 'body_b.left', values: { carrier_ref: 'body_b', wheel_body_ref: 'body_b', hinge_ref: 'hinge_b', side: 'left' } },
      { kind: 'kind_interface', name: 'body_b.right', values: { carrier_ref: 'body_b', wheel_body_ref: 'body_b', hinge_ref: null, side: 'right' } },
      { kind: 'kind_body', name: 'body_c', values: { size_quantity: 2, offset_quantity: [0, 0, 0], turn_quantity: aligned }, free: true },
    ],
    settings: [
      { word: 'setting_constant', properties: [{ name: 'constant_quantity', value_kind: 'number', editable: true }], values: { constant_quantity: null } },
      { word: 'setting_identity', properties: [{ name: 'identity_text', value_kind: 'text', editable: false }], values: {} },
      {
        word: 'setting_wheel',
        properties: [
          { name: 'radius_quantity', value_kind: 'number', editable: true, section: { en: 'Size', zh: '大小' } },
          { name: 'profile_text', value_kind: 'text', editable: false, section: { en: 'Shape', zh: '形状' } },
          { name: 'mode_choice', value_kind: 'token', editable: true, choices: ['mode_a', 'mode_b'], section: { en: 'Shape', zh: '形状' } },
        ],
        values: { radius_quantity: 0.43, profile_text: 'made_up_profile.txt', mode_choice: 'mode_a' },
      },
    ],
    drawings: {
      rigid_bodies: [
        { element: { kind: 'kind_body', name: 'body_a' }, rotation_drawing_from_body: identity, origin_in_drawing_frame_meters: [0, 0, -1], center_of_mass_in_drawing_frame_meters: [0, 0, -1] },
        { element: { kind: 'kind_body', name: 'body_b' }, rotation_drawing_from_body: identity, origin_in_drawing_frame_meters: [5, 0, -0.5], center_of_mass_in_drawing_frame_meters: [5, 0, -0.5] },
        { element: { kind: 'kind_body', name: 'body_c' }, rotation_drawing_from_body: identity, origin_in_drawing_frame_meters: [-5, 0, -1], center_of_mass_in_drawing_frame_meters: [-5, 0, -1] },
      ],
      fixed_frames: [{ element: { kind: 'kind_frame', name: 'frame_a' }, rotation_drawing_from_frame: identity, origin_in_drawing_frame_meters: [0, 0, -1] }],
      revolute_joints: [{ element: { kind: 'kind_hinge', name: 'hinge_b' }, location_in_drawing_frame_meters: [5, 0, -0.5], axis_in_drawing_frame: [0, 1, 0] }],
      ball_rpy_joints: [],
      weld_joints: [],
      force_elements: [
        { element: { kind: 'kind_spring', name: 'spring_a' }, is_constraint: false, reference_end_in_drawing_frame_meters: [0, 0, -1], opposite_end_in_drawing_frame_meters: [5, 0, -0.5] },
      ],
      wheels: [
        {
          element: { kind: 'kind_interface', name: 'body_b.left' },
          wheel_body: { kind: 'kind_body', name: 'body_b' },
          datum_in_drawing_frame_meters: [5, -0.75, -0.43],
          outward_spin_axis_in_drawing_frame: [0, -1, 0],
          nominal_rolling_radius_meters: 0.43,
        },
        {
          element: { kind: 'kind_interface', name: 'body_b.right' },
          wheel_body: { kind: 'kind_body', name: 'body_b' },
          datum_in_drawing_frame_meters: [5, 0.75, -0.43],
          outward_spin_axis_in_drawing_frame: [0, 1, 0],
          nominal_rolling_radius_meters: 0.43,
        },
      ],
    },
  };
}
