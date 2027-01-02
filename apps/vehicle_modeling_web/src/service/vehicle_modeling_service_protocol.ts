// The modelling service's answers, as the interface reads them. The protocol
// is stated at the top of apps/vehicle_modeling_web/modeling_service/vehicle_modeling_service.cc.
// Answers come from our own service, so they are read leniently: only the
// fields the interface uses are read, unknown fields are ignored, and a field
// that is used but missing or of the wrong shape fails loudly.

export interface ElementReference {
  kind: string;
  name: string;
  builtin?: boolean;
  title?: BilingualTitle;
}

/** A name for people, in English and Chinese, as the service gives it. */
export interface BilingualTitle {
  en: string;
  zh: string;
}

/**
 * Instance and element addresses retain every slash-separated instance segment.
 * The settings word is the service's; the interface passes it on and never reads it.
 */
export interface SequenceLocation { group: string; table: string; index: number | null }
export type RemovableSubject = { element: ElementReference } | { instance: string };
export type PropertySubject = RemovableSubject | { settings: string } | { sequence: SequenceLocation };

export type Vector3 = [number, number, number];
/** Three rows of a 3x3 matrix: a rotation in the preview's drawings; in a rotation property, what the record holds. */
export type MatrixRows = [Vector3, Vector3, Vector3];

/**
 * A rotation property's value as read. The matrix is what the record holds, null where it holds a quaternion that is
 * not of unit length. The angles are the three in radians that give it, roll about x, pitch about y and yaw about z,
 * turned about the fixed axes in that order; null where what the record holds is no rotation.
 */
export interface RotationReading {
  matrixRows: MatrixRows | null;
  rollPitchYawRadians: Vector3 | null;
}

/** A rotation as set_property and add_element take it: three angles in radians, which replace what the record holds. */
export interface RotationByAngles {
  roll_pitch_yaw_radians: Vector3;
}

export function rotationByAngles(rollPitchYawRadians: Vector3): RotationByAngles {
  return { roll_pitch_yaw_radians: rollPitchYawRadians };
}

/** Whether a value sent is a rotation given by its angles. */
export function isRotationByAngles(value: unknown): value is RotationByAngles {
  return typeof value === 'object' && value !== null && 'roll_pitch_yaw_radians' in value;
}

/** The open session after an accepted command, as every accepted answer states it. */
export interface SessionAfterCommand {
  revision: number;
  canUndo: boolean;
  canRedo: boolean;
  /** The project differs from the state it was last saved in or, before any save, the state it was opened in. */
  hasUnsavedChanges: boolean;
}

/** An accepted command's answer: the session after it, and the command's own result. */
export interface Accepted {
  ok: true;
  /** Null while no vehicle is open, when only get_session and list_vehicle_projects are accepted. */
  session: SessionAfterCommand | null;
  result: unknown;
}

export interface LocatedMessage {
  /** The subject or property the message concerns; for add_element, the element that was to be created. */
  subject: PropertySubject | null;
  property: string | null;
  message: string;
  /** The message in Chinese, where the service has it. */
  messageZh: string | null;
}

export type Refusal = LocatedMessage;
export type ServiceAnswer = Accepted | { ok: false; refusal: Refusal };

/** A project file as the service names it: the folder of projects it lies in, and the project's name. */
export interface VehicleProjectFile {
  directory: string;
  name: string;
}

/** What get_session says is open: nothing, or a vehicle with the project file the session is associated with, if any. */
export type ServiceSessionDescription = { open: false } | { open: true; vehicleProjectFile: VehicleProjectFile | null; sourceFile: string | null; modelOnly: boolean };

export interface Outline {
  vehicleName: string;
  /** Every element, kind by kind in the service's order. */
  elements: ElementReference[];
}

/** What a row's "+" creates: an element kind, with the properties the row fixes for it. */
export interface CreationOffer {
  kind: string;
  fixedProperties: Readonly<Record<string, unknown>>;
}

export interface CommandFormField {
  name: string;
  title: BilingualTitle;
  kind: 'text' | 'number' | 'file' | 'files' | 'choices';
  required: boolean;
  accept: string;
  /** Of a choices field, which takes any number of them. */
  options: { label: string; value: string }[];
}

export interface CommandReportLine {
  title: BilingualTitle;
  text: string;
}

/**
 * A choice, or a form whose note says what applying it changes, with a list of any length of what it keeps.
 * A form that previews can be sent with preview true, to report what applying it would change, and is sent
 * with preview false to apply it.
 */
export type CommandAction = { command: string; title: BilingualTitle } & (
  { parameter: string; options: { label: string; value: string }[] }
  | { fields: CommandFormField[]; note: BilingualTitle | null; keeps: string[]; previews: boolean }
);

/**
 * A row of the model tree, as the service describes it: the interface draws
 * what it is given and knows none of the rows.
 */
export interface ModelTreeNode {
  /** Unique in the tree, and the same for the same row across edits, a rename of its element excepted. */
  key: string;
  /** Null for an element's row, which shows the element's name. */
  title: BilingualTitle | null;
  /** What selecting the row selects; null for a row that only groups. */
  subject: PropertySubject | null;
  /** False while what the row stands for is not provided yet. */
  provided: boolean;
  /** One line shown with the row. */
  note: BilingualTitle | null;
  /** Instance owning the row’s creation actions, omitted at the root. */
  owner?: string;
  creates: CreationOffer[];
  /** The bodies the row's "+" attaches, in outline order. */
  attaches: ElementReference[];
  /** Actions available in the properties panel when this row is selected. */
  actions: CommandAction[];
  canAddInstance?: boolean;
  children: ModelTreeNode[];
}

export interface CheckReport {
  passed: boolean;
  refusals: LocatedMessage[];
  warnings: LocatedMessage[];
  coverageStatements: string[];
}

export type ItemTitles = Readonly<Record<string, BilingualTitle>>;

export interface TokenChoices {
  choices: readonly string[];
  choiceTitles: ItemTitles;
  colorSwatches?: boolean;
}

export type TimeCurve = { interpolation: string; points: { time_seconds: number; value: number }[] };
export type TimeValueDescription = Extract<PropertyDescription, { valueKind: 'time_value' }>;

export type CurvePoint = Readonly<Record<string, number>>;
export type ReferenceNumberRow = Readonly<Record<string, string | number>>;

/** The value kind of a curve, a list of rows of numbers. */
export const curveValueKind = 'saturated_piecewise_linear_damper_curve';

/**
 * A property value by its value kind, beside what the kind says about the
 * value: the kinds a reference may name and whether it may name none, the
 * choices of a token, the fields of a curve's rows. A value is null where the
 * subject holds no value, and where an optional reference names none.
 */
export type PropertyValue =
  | { valueKind: 'number'; value: number | null }
  | ({ valueKind: 'time_value'; constantTitle: BilingualTitle; timeTitle: BilingualTitle;
       derivativeTitle?: BilingualTitle; value: number | TimeCurve } & TokenChoices)
  | { valueKind: 'vector3'; componentTitles: BilingualTitle[]; value: Vector3 | null }
  | { valueKind: 'rotation'; value: RotationReading | null }
  /** The element's own name; setting it renames the element. */
  | { valueKind: 'element_name'; value: string | null }
  | { valueKind: 'element_reference'; referencedKinds: string[]; candidates: ElementReference[]; optional: boolean; value: string | null }
  | ({ valueKind: 'token'; value: string | null } & TokenChoices)
  | { valueKind: 'reference_number_rows'; referencedKinds: string[]; candidates: ElementReference[];
      rowFields: [string, string]; rowFieldTitles: ItemTitles; value: ReferenceNumberRow[] | null }
  | { valueKind: typeof curveValueKind; rowFields: string[]; rowFieldTitles: ItemTitles; value: CurvePoint[] | null }
  /** A text shown as it is: never an element's own name and never a reference. */
  | { valueKind: 'text'; value: string | null };

export type PropertyReading = {
  name: string;
  title: BilingualTitle;
  editable: boolean;
  /** The section the property is shown in; consecutive properties with the same section form one. */
  section: BilingualTitle | null;
} & PropertyValue;

type WithoutValue<Reading> = Reading extends unknown ? Omit<Reading, 'value'> : never;

/** What a property is, without a value: as describe_element_kinds states it for a kind. */
export type PropertyDescription = WithoutValue<PropertyReading>;

/**
 * How the elements of a kind are attached, as describe_element_kinds states
 * it for the one kind that is: free in the world, or by a joint of one of the
 * joint kinds, whose one end is on the element and whose other end names the
 * frame it is held at.
 */
export interface AttachmentDescription {
  title: BilingualTitle;
  freeTitle: BilingualTitle;
  /** What the joint an element hangs on is shown under. */
  jointTitle: BilingualTitle;
  /** What the frame it is held at is shown under. */
  heldAtTitle: BilingualTitle;
  jointKinds: string[];
  /** The joint's property naming its end on the attached element. */
  bodyEndProperty: string;
  /** The joint's property naming the frame the element is held at. */
  otherEndProperty: string;
  /** Parent frames available when creating an element in this model. */
  framesItCanBeHeldAt: ElementReference[];
  /** The element's properties only one that moves freely has. */
  freeOnlyProperties: string[];
}

/** An element kind, its name for people, its properties in the order get_properties returns them, and how its elements are attached. */
export interface ElementKindDescription {
  kind: string;
  title: BilingualTitle;
  properties: PropertyDescription[];
  /** A related subject offered in the property panel for this kind. */
  link?: { title: BilingualTitle; subject: PropertySubject };
  /** Null for every kind but the one whose elements are attached. */
  attachment: AttachmentDescription | null;
}

/** How an element is attached now and what can be changed, as get_properties states it with its properties. */
export interface Attachment {
  /** One short line saying how it is held, naming no element. */
  summary: BilingualTitle;
  /** One line more: what is the matter, or why something cannot be changed. */
  note: BilingualTitle | null;
  /** The joint it hangs on. */
  joint: ElementReference | null;
  /** The frame at that joint's other end: an element of a kind a frame is, a body or a fixed frame. */
  heldAt: ElementReference | null;
  canBecomeFree: boolean;
  canTakeJoint: boolean;
  /** What the joint's end on it may name: itself, then its frames. */
  framesOnBody: ElementReference[];
  /** What the joint's other end may name. */
  framesItCanBeHeldAt: ElementReference[];
}

/** What an attachment is set to: moving freely, or a joint of a kind, with its name and properties. */
export type AttachmentSetting = { free: true } | { joint: { kind: string; name: string; properties: Readonly<Record<string, unknown>> } };

/** A body or fixed frame drawn at its pose; `rotationDrawingFromLocal` takes its own components to the drawing frame. */
export interface PosedDrawing {
  element: ElementReference;
  rotationDrawingFromLocal: MatrixRows;
  originInDrawingFrameMeters: Vector3;
}

interface PartReference {
  element: ElementReference;
  body: ElementReference;
}

export interface PartAppearance {
  appearance: string;
  color?: string;
}

export type PartShape =
  | (PartAppearance & (
    | { kind: 'box'; centerInBodyFrameMeters: Vector3; sizeMeters: Vector3; cornerRadiusMeters: number }
    | { kind: 'cylinder'; startInBodyFrameMeters: Vector3; endInBodyFrameMeters: Vector3; radiusMeters: number }
    | { kind: 'sphere'; centerInBodyFrameMeters: Vector3; radiusMeters: number }))
  | { kind: 'axes'; originInBodyFrameMeters: Vector3; lengthMeters: number };

export type VisualPart = PartReference & PartShape;

export interface WheelSectionSizes {
  widthMeters: number;
  backFaceOffsetMeters: number;
  flangeHeightMeters: number;
  flangeThicknessMeters: number;
  rimDepthMeters: number;
  webThicknessMeters: number;
  hubRadiusMeters: number;
  hubLengthMeters: number;
}

export interface VisualGeometry {
  parts: VisualPart[];
  wheelSections: ReadonlyMap<string, WheelSectionSizes>;
  problems: string[];
}

export interface JointDrawing {
  element: ElementReference;
  locationInDrawingFrameMeters: Vector3;
}

export interface RevoluteJointDrawing extends JointDrawing {
  /** A unit vector. */
  axisInDrawingFrame: Vector3;
}

export interface ForceElementDrawing {
  element: ElementReference;
  isConstraint: boolean;
  referenceEndInDrawingFrameMeters: Vector3;
  oppositeEndInDrawingFrameMeters: Vector3;
}

/** A wheel of a contact interface (`element`), turning with its wheel body. */
export interface WheelDrawing {
  element: ElementReference;
  wheelBody: ElementReference;
  /** The centre of the nominal rolling circle. */
  datumInDrawingFrameMeters: Vector3;
  /** A unit vector along the spin axis, from the wheel's back face to its outer face. */
  outwardSpinAxisInDrawingFrame: Vector3;
  nominalRollingRadiusMeters: number;
}

/**
 * What the 3D view draws, in the drawing frame: +x forward, +y right, +z down,
 * metres. Every drawing names the element it shows. projectRevision is the
 * revision it was computed from.
 */
export interface Preview {
  projectRevision: number;
  gridFrame: { rotation: MatrixRows; origin: Vector3; gridTitle: BilingualTitle } | null;
  pathFrames: { rotation: MatrixRows; origin: Vector3 }[];
  pathExtensionLengths: [number, number];
  sweptSections: [number, number][][];
  sectionFrames: Preview['pathFrames'][];
  rigidBodies: (PosedDrawing & { centerOfMassInDrawingFrameMeters: Vector3 })[];
  fixedFrames: PosedDrawing[];
  revoluteJoints: RevoluteJointDrawing[];
  ballRpyJoints: JointDrawing[];
  weldJoints: JointDrawing[];
  forceElements: ForceElementDrawing[];
  wheels: WheelDrawing[];
}

function field(object: unknown, key: string, what: string): unknown {
  if (typeof object !== 'object' || object === null || !(key in object)) {
    throw new Error(`modelling service answer: ${what}.${key} is missing`);
  }
  return (object as Record<string, unknown>)[key];
}

function number(value: unknown, what: string): number {
  if (typeof value !== 'number') throw new Error(`modelling service answer: ${what} is not a number`);
  return value;
}

function text(value: unknown, what: string): string {
  if (typeof value !== 'string') throw new Error(`modelling service answer: ${what} is not a string`);
  return value;
}

function truth(value: unknown, what: string): boolean {
  if (typeof value !== 'boolean') throw new Error(`modelling service answer: ${what} is not true or false`);
  return value;
}

function list(value: unknown, what: string): unknown[] {
  if (!Array.isArray(value)) throw new Error(`modelling service answer: ${what} is not a list`);
  return value;
}

function vector(value: unknown, what: string): Vector3 {
  const entries = list(value, what);
  if (entries.length !== 3) throw new Error(`modelling service answer: ${what} does not have three entries`);
  return [number(entries[0], what), number(entries[1], what), number(entries[2], what)];
}

function matrixRows(value: unknown, what: string): MatrixRows {
  const rows = list(value, what);
  if (rows.length !== 3) throw new Error(`modelling service answer: ${what} does not have three rows`);
  return [vector(rows[0], `${what} row 0`), vector(rows[1], `${what} row 1`), vector(rows[2], `${what} row 2`)];
}

function texts(value: unknown, what: string): string[] {
  return list(value, what).map((entry) => text(entry, what));
}

export function readElement(value: unknown, what: string): ElementReference {
  const element = value as { builtin?: unknown; title?: unknown };
  return {
    kind: text(field(value, 'kind', what), `${what}.kind`),
    name: text(field(value, 'name', what), `${what}.name`),
    ...(element.builtin !== undefined && { builtin: truth(element.builtin, `${what}.builtin`) }),
    ...(element.title !== undefined && { title: readTitle(element.title, `${what}.title`) }),
  };
}

function nullable<T>(value: unknown, read: (present: unknown) => T): T | null {
  return value === null ? null : read(value);
}

/** A rotation property's value: either part may be null where the record holds no rotation. */
function rotationReading(value: unknown, what: string): RotationReading {
  return {
    matrixRows: nullable(field(value, 'matrix_rows', what), (rows) => matrixRows(rows, `${what}.matrix_rows`)),
    rollPitchYawRadians: nullable(field(value, 'roll_pitch_yaw_radians', what), (angles) => vector(angles, `${what}.roll_pitch_yaw_radians`)),
  };
}

function readTitle(value: unknown, what: string): BilingualTitle {
  return { en: text(field(value, 'en', what), `${what}.en`), zh: text(field(value, 'zh', what), `${what}.zh`) };
}

/** A selectable element, instance, settings page, table or row. */
export function readSubject(value: unknown, what: string): PropertySubject {
  if (typeof value === 'object' && value !== null && 'element' in value) {
    return { element: readElement(field(value, 'element', what), `${what}.element`) };
  }
  if (typeof value === 'object' && value !== null && 'instance' in value) {
    return { instance: text(value.instance, `${what}.instance`) };
  }
  if (typeof value === 'object' && value !== null && 'sequence' in value) {
    const sequence = value.sequence;
    const index = nullable(field(sequence, 'index', what), (raw) => {
      const n = number(raw, what);
      if (!Number.isSafeInteger(n) || n < 0) throw new Error('invalid sequence index');
      return n;
    });
    return { sequence: { group: choiceText(field(sequence, 'group', what), what), table: choiceText(field(sequence, 'table', what), what), index } };
  }
  return { settings: text(field(value, 'settings', what), `${what}.settings`) };
}

function readLocatedMessage(value: unknown, what: string): LocatedMessage {
  return {
    subject: nullable(field(value, 'subject', what), (subject) => readSubject(subject, `${what}.subject`)),
    property: nullable(field(value, 'property', what), (property) => text(property, `${what}.property`)),
    message: text(field(value, 'message', what), `${what}.message`),
    messageZh: nullable(field(value, 'message_zh', what), (message) => text(message, `${what}.message_zh`)),
  };
}

export function readAnswer(json: unknown): ServiceAnswer {
  if (field(json, 'ok', 'answer') === true) {
    // While nothing is open the four session fields are null; the revision says which it is.
    const revision = field(json, 'revision', 'answer');
    return {
      ok: true,
      session:
        revision === null
          ? null
          : {
              revision: number(revision, 'answer.revision'),
              canUndo: truth(field(json, 'can_undo', 'answer'), 'answer.can_undo'),
              canRedo: truth(field(json, 'can_redo', 'answer'), 'answer.can_redo'),
              hasUnsavedChanges: truth(field(json, 'has_unsaved_changes', 'answer'), 'answer.has_unsaved_changes'),
            },
      result: field(json, 'result', 'answer'),
    };
  }
  return { ok: false, refusal: readLocatedMessage(field(json, 'error', 'answer'), 'error') };
}

export function readServiceSessionDescription(result: unknown): ServiceSessionDescription {
  if (!truth(field(result, 'open', 'get_session'), 'get_session.open')) {
    return { open: false };
  }
  return {
    open: true,
    vehicleProjectFile: nullable(field(result, 'vehicle_project_file', 'get_session'), (file) => ({
      directory: text(field(file, 'directory', 'vehicle_project_file'), 'vehicle_project_file.directory'),
      name: text(field(file, 'name', 'vehicle_project_file'), 'vehicle_project_file.name'),
    })),
    sourceFile: (result as { source_file?: string }).source_file ?? null,
    modelOnly: (result as { model_only?: boolean }).model_only ?? false,
  };
}

/** The names of the projects in a folder of projects, sorted, as list_vehicle_projects gives them. */
export function readVehicleProjectNames(result: unknown): string[] {
  return texts(field(result, 'vehicle_projects', 'list_vehicle_projects'), 'list_vehicle_projects.vehicle_projects');
}

function readVisualPart(part: unknown): VisualPart {
  const element = readElement(field(part, 'element', 'visual part'), 'visual part.element');
  const body = readElement(field(part, 'body', 'visual part'), 'visual part.body');
  const kind = text(field(part, 'shape', 'visual part'), 'visual part.shape');
  const point = (key: string) => vector(field(part, key, element.name), key);
  const length = (key: string) => number(field(part, key, element.name), key);
  if (kind === 'axes') return { element, body, kind, originInBodyFrameMeters: point('origin_in_body_frame_meters'), lengthMeters: length('length_meters') };
  const { color } = part as { color?: unknown };
  const surface = { appearance: text(field(part, 'appearance', element.name), 'visual part.appearance'),
    ...(color === undefined ? {} : { color: text(color, 'visual part.color') }) };
  switch (kind) {
    case 'box':
      return { element, body, kind, ...surface, centerInBodyFrameMeters: point('center_in_body_frame_meters'), sizeMeters: point('size_meters'), cornerRadiusMeters: length('corner_radius_meters') };
    case 'cylinder':
      return { element, body, kind, ...surface, startInBodyFrameMeters: point('start_in_body_frame_meters'), endInBodyFrameMeters: point('end_in_body_frame_meters'), radiusMeters: length('radius_meters') };
    case 'sphere':
      return { element, body, kind, ...surface, centerInBodyFrameMeters: point('center_in_body_frame_meters'), radiusMeters: length('radius_meters') };
    default:
      throw new Error(`modelling service answer: unknown drawing primitive '${kind}'`);
  }
}

/** Drawable geometry at the current edit, including parts on bodies without a preview pose. */
export function readVisualGeometry(result: unknown): VisualGeometry {
  const wheelSections = new Map<string, WheelSectionSizes>();
  for (const group of list(field(result, 'wheel_sections', 'get_visual_geometry'), 'wheel_sections')) {
    const wheel = field(group, 'section', 'wheel_sections');
    const length = (key: string) => number(field(wheel, key, 'section'), key);
    const sizes = {
      widthMeters: length('width_meters'), backFaceOffsetMeters: length('back_face_offset_meters'),
      flangeHeightMeters: length('flange_height_meters'), flangeThicknessMeters: length('flange_thickness_meters'),
      rimDepthMeters: length('rim_depth_meters'), webThicknessMeters: length('web_thickness_meters'),
      hubRadiusMeters: length('hub_radius_meters'), hubLengthMeters: length('hub_length_meters'),
    };
    for (const name of texts(field(group, 'interfaces', 'wheel_sections'), 'interfaces')) wheelSections.set(name, sizes);
  }
  return {
    parts: list(field(result, 'parts', 'get_visual_geometry'), 'parts').map(readVisualPart),
    wheelSections,
    problems: texts(field(result, 'problems', 'get_visual_geometry'), 'problems'),
  };
}

export function readOutline(result: unknown): Outline {
  return {
    vehicleName: text(field(result, 'vehicle_name', 'outline'), 'outline.vehicle_name'),
    elements: list(field(result, 'elements', 'outline'), 'outline.elements').map((element) => readElement(element, 'outline element')),
  };
}

export function readCheckReport(result: unknown): CheckReport {
  const messages = (key: 'refusals' | 'warnings') =>
    list(field(result, key, 'check'), `check.${key}`).map((entry) => readLocatedMessage(entry, `check.${key} entry`));
  return {
    passed: truth(field(result, 'passed', 'check'), 'check.passed'),
    refusals: messages('refusals'),
    warnings: messages('warnings'),
    coverageStatements: texts(field(result, 'coverage_statements', 'check'), 'check.coverage_statements'),
  };
}

/** A curve's rows, each read by the property's row fields. */
function curve(value: unknown, rowFields: readonly string[], what: string): CurvePoint[] {
  return list(value, what).map((row) => Object.fromEntries(rowFields.map((rowField) => [rowField, number(field(row, rowField, what), `${what}.${rowField}`)])));
}

function readItemTitles(property: unknown, key: string, items: readonly string[], name: string): ItemTitles {
  const titles = field(property, key, name);
  return Object.fromEntries(items.map((item) => [item, readTitle(field(titles, item, key), item)]));
}

function propertyDescription(property: unknown): PropertyDescription {
  const name = text(field(property, 'name', 'property'), 'property.name');
  const valueKind = text(field(property, 'value_kind', name), `${name}.value_kind`);
  const described = {
    name,
    title: readTitle(field(property, 'title', name), name),
    editable: truth(field(property, 'editable', name), `${name}.editable`),
    section: nullable(field(property, 'section', name), (section) => readTitle(section, `${name}.section`)),
  };
  switch (valueKind) {
    case 'vector3':
      return { ...described, valueKind, componentTitles: list(field(property, 'component_titles', name), name).map((label) => readTitle(label, name)) };
    case 'number':
    case 'rotation':
    case 'element_name':
    case 'text':
      return { ...described, valueKind };
    case 'element_reference':
      return {
        ...described,
        valueKind,
        referencedKinds: texts(field(property, 'referenced_kinds', name), `${name}.referenced_kinds`),
        candidates: elementList(field(property, 'candidates', name), `${name}.candidates`),
        optional: truth(field(property, 'optional', name), `${name}.optional`),
      };
    case 'time_value':
    case 'token': {
      const choices = texts(field(property, 'choices', name), `${name}.choices`);
      const choiceTitles = readItemTitles(property, 'choice_titles', choices, name);
      if (valueKind === 'time_value') {
        const derivative = (property as { derivative_title?: unknown }).derivative_title;
        return { ...described, valueKind, choices, choiceTitles,
          constantTitle: readTitle(field(property, 'constant_title', name), name),
          timeTitle: readTitle(field(property, 'time_title', name), name),
          ...(derivative === undefined ? {} : { derivativeTitle: readTitle(derivative, name) }) };
      }
      const hint = (property as { color_swatches?: unknown }).color_swatches;
      return { ...described, valueKind, choices, choiceTitles,
        ...(hint === undefined ? {} : { colorSwatches: truth(hint, `${name}.color_swatches`) }) };
    }
    case 'reference_number_rows': {
      const rowFields = texts(field(property, 'row_fields', name), name);
      if (rowFields.length !== 2) throw new Error('Expected two columns for ' + name);
      return { ...described, valueKind, rowFields: [rowFields[0]!, rowFields[1]!],
        referencedKinds: texts(field(property, 'referenced_kinds', name), name),
        candidates: elementList(field(property, 'candidates', name), name),
        rowFieldTitles: readItemTitles(property, 'row_field_titles', rowFields, name) };
    }
    case curveValueKind: {
      const rowFields = texts(field(property, 'row_fields', name), `${name}.row_fields`);
      return { ...described, valueKind, rowFields, rowFieldTitles: readItemTitles(property, 'row_field_titles', rowFields, name) };
    }
    default:
      throw new Error(`modelling service answer: ${name} has the value kind '${valueKind}', which the interface cannot show`);
  }
}

function propertyReading(property: unknown): PropertyReading {
  const description = propertyDescription(property);
  const value = field(property, 'value', description.name);
  const what = description.name;
  switch (description.valueKind) {
    case 'time_value': {
      if (typeof value === 'number') return { ...description, value: number(value, what) };
      const interpolation = text(field(value, 'interpolation', what), what);
      if (!description.choices.includes(interpolation)) throw new Error(`Unknown interpolation for ${what}`);
      const points = list(field(value, 'points', what), what).map((row) => ({
        time_seconds: number(field(row, 'time_seconds', what), what),
        value: number(field(row, 'value', what), what),
      }));
      return { ...description, value: { interpolation, points } };
    }
    case 'number':
      return { ...description, value: nullable(value, (present) => number(present, what)) };
    case 'vector3':
      return { ...description, value: nullable(value, (present) => vector(present, what)) };
    case 'rotation':
      return { ...description, value: nullable(value, (present) => rotationReading(present, what)) };
    case 'element_name':
    case 'element_reference':
    case 'token':
    case 'text':
      return { ...description, value: nullable(value, (present) => text(present, what)) };
    case 'reference_number_rows': {
      const [reference, amount] = description.rowFields;
      return { ...description, value: nullable(value, (present) =>
        list(present, what).map((row) => ({
          [reference]: text(field(row, reference, what), what),
          [amount]: number(field(row, amount, what), what),
        }))) };
    }
    case curveValueKind:
      return { ...description, value: nullable(value, (present) => curve(present, description.rowFields, what)) };
  }
}

export function readProperties(result: unknown): PropertyReading[] {
  return list(field(result, 'properties', 'properties'), 'properties').map(propertyReading);
}

export type DefinitionReference = { file: string } | { data_file: string };
export interface NamedFile {
  name: string;
  file: string;
}
export interface DefinitionChoices {
  projects: NamedFile[];
}

export function readSelectionProperties(result: unknown) {
  const reading = result as { can_remove: boolean };
  return {
    properties: readProperties(result), attachment: readAttachment(result),
    canRemove: reading.can_remove,
  };
}

function elementList(value: unknown, what: string): ElementReference[] {
  return list(value, what).map((element) => readElement(element, what));
}

/** The attachment get_properties states beside a subject's properties; null for every subject but an attached element. */
export function readAttachment(result: unknown): Attachment | null {
  return nullable(field(result, 'attachment', 'properties'), (attachment) => ({
    summary: readTitle(field(attachment, 'summary', 'attachment'), 'attachment.summary'),
    note: nullable(field(attachment, 'note', 'attachment'), (note) => readTitle(note, 'attachment.note')),
    joint: nullable(field(attachment, 'joint', 'attachment'), (joint) => readElement(joint, 'attachment.joint')),
    heldAt: nullable(field(attachment, 'held_at', 'attachment'), (heldAt) => readElement(heldAt, 'attachment.held_at')),
    canBecomeFree: truth(field(attachment, 'can_become_free', 'attachment'), 'attachment.can_become_free'),
    canTakeJoint: truth(field(attachment, 'can_take_joint', 'attachment'), 'attachment.can_take_joint'),
    framesOnBody: elementList(field(attachment, 'frames_on_body', 'attachment'), 'attachment.frames_on_body'),
    framesItCanBeHeldAt: elementList(field(attachment, 'frames_it_can_be_held_at', 'attachment'), 'attachment.frames_it_can_be_held_at'),
  }));
}

function attachmentDescription(value: unknown, kind: string): AttachmentDescription {
  const what = `${kind}.attachment`;
  return {
    title: readTitle(field(value, 'title', what), `${what}.title`),
    freeTitle: readTitle(field(value, 'free_title', what), `${what}.free_title`),
    jointTitle: readTitle(field(value, 'joint_title', what), `${what}.joint_title`),
    heldAtTitle: readTitle(field(value, 'held_at_title', what), `${what}.held_at_title`),
    jointKinds: texts(field(value, 'joint_kinds', what), `${what}.joint_kinds`),
    bodyEndProperty: text(field(value, 'body_end_property', what), `${what}.body_end_property`),
    otherEndProperty: text(field(value, 'other_end_property', what), `${what}.other_end_property`),
    framesItCanBeHeldAt: elementList(field(value, 'frames_it_can_be_held_at', what), `${what}.frames_it_can_be_held_at`),
    freeOnlyProperties: texts(field(value, 'free_only_properties', what), `${what}.free_only_properties`),
  };
}

export function readElementKinds(result: unknown): ElementKindDescription[] {
  return list(field(result, 'element_kinds', 'describe_element_kinds'), 'element_kinds').map((entry) => {
    const kind = text(field(entry, 'kind', 'element kind'), 'element kind.kind');
    const link = (entry as { link?: unknown }).link;
    return {
      kind,
      title: readTitle(field(entry, 'title', kind), `${kind}.title`),
      properties: list(field(entry, 'properties', kind), `${kind}.properties`).map(propertyDescription),
      link: link === undefined ? undefined : {
        title: readTitle(field(link, 'title', kind), 'link.title'),
        subject: readSubject(field(link, 'subject', kind), 'link.subject'),
      },
      attachment: nullable(field(entry, 'attachment', kind), (attachment) => attachmentDescription(attachment, kind)),
    };
  });
}

function choiceText(value: unknown, what: string): string {
  const result = text(value, what);
  if (!result.trim()) throw new Error(`modelling service answer: ${what} is empty`);
  return result;
}

function readChoiceOptions(options: unknown, what: string) {
  return list(options, `${what}.options`).map((option) => ({
    label: choiceText(field(option, 'label', what), `${what}.option.label`),
    value: choiceText(field(option, 'value', what), `${what}.option.value`),
  }));
}

function readCommandField(item: unknown): CommandFormField {
  const name = text(field(item, 'name', 'command field'), 'command field.name');
  const kind = field(item, 'kind', name);
  if (kind !== 'text' && kind !== 'number' && kind !== 'file' && kind !== 'files' && kind !== 'choices') throw new Error(`unknown form field kind for '${name}'`);
  const title = readTitle(field(item, 'title', name), name);
  return { name, kind, title, required: truth(field(item, 'required', name), name), accept: text(field(item, 'accept', name), name),
    options: readChoiceOptions(field(item, 'options', name), name) };
}

/** What a command says of its result, which most leave out. */
export function readCommandReport(result: unknown): CommandReportLine[] {
  return typeof result === 'object' && result !== null && 'report' in result
    ? list(result.report, 'report').map((line) => ({
      title: readTitle(field(line, 'title', 'report'), 'report.title'), text: text(field(line, 'text', 'report'), 'report.text') })) : [];
}

function readCommandAction(action: unknown, key: string): CommandAction {
  const command = choiceText(field(action, 'command', key), `${key}.command`);
  const title = readTitle(field(action, 'title', command), `${command}.title`);
  if ('fields' in (action as object)) {
    const fields = list(field(action, 'fields', command), `${command}.fields`).map(readCommandField);
    return { command, title, fields, note: nullable(field(action, 'note', command), (note) => readTitle(note, `${command}.note`)),
      keeps: texts(field(action, 'keeps', command), `${command}.keeps`), previews: truth(field(action, 'previews', command), `${command}.previews`) };
  }
  const parameter = choiceText(field(action, 'parameter', command), `${command}.parameter`);
  return { command, title, parameter, options: readChoiceOptions(field(action, 'options', command), command) };
}

function modelTreeNode(node: unknown): ModelTreeNode {
  const { owner } = node as { owner?: string };
  const key = text(field(node, 'key', 'model tree row'), 'model tree row.key');
  const title = nullable(field(node, 'title', key), (label) => readTitle(label, `${key}.title`));
  return {
    key, title,
    ...(owner && { owner }),
    ...('can_add_instance' in (node as object) && { canAddInstance: truth(field(node, 'can_add_instance', key), key) }),
    subject: nullable(field(node, 'subject', key), (subject) => readSubject(subject, `${key}.subject`)),
    provided: truth(field(node, 'provided', key), `${key}.provided`),
    note: nullable(field(node, 'note', key), (note) => readTitle(note, `${key}.note`)),
    creates: list(field(node, 'creates', key), `${key}.creates`).map((offer) => ({
      kind: text(field(offer, 'kind', `${key} offer`), `${key} offer.kind`),
      fixedProperties: field(offer, 'fixed_properties', `${key} offer`) as Readonly<Record<string, unknown>>,
    })),
    actions: list(field(node, 'actions', key), `${key}.actions`).map((action) => readCommandAction(action, key)),
    attaches: elementList(field(node, 'attaches', key), `${key}.attaches`),
    children: list(field(node, 'children', key), `${key}.children`).map(modelTreeNode),
  };
}

/** The model tree as get_model_tree describes it: its first-level rows, each with the rows under it. */
export function readModelTree(result: unknown): ModelTreeNode[] {
  return list(field(result, 'nodes', 'get_model_tree'), 'get_model_tree.nodes').map(modelTreeNode);
}

/** The element an accepted add_element created. */
export function readCreatedElement(result: unknown): ElementReference {
  return readElement(field(result, 'element', 'add_element'), 'add_element.element');
}

/** The subject an accepted set_property leaves: an element under its new name after a rename. */
export function readEditedSubject(result: unknown): PropertySubject {
  return readSubject(field(result, 'subject', 'set_property'), 'set_property.subject');
}

/** What remove_element removed, or get_removal_consequences says it would: the element and everything with it. */
export function readRemovedElements(result: unknown): ElementReference[] {
  return list(field(result, 'removed_elements', 'removal'), 'removal.removed_elements').map((element) => readElement(element, 'removed element'));
}

export function readRemovalConsequences(result: unknown): { removedElements: ElementReference[]; note?: BilingualTitle } {
  const removedElements = readRemovedElements(result);
  return typeof result === 'object' && result !== null && 'note' in result
    ? { removedElements, note: readTitle(result.note, 'get_removal_consequences.note') }
    : { removedElements };
}

function posed(value: unknown, rotationKey: string, what: string): PosedDrawing {
  return {
    element: readElement(field(value, 'element', what), `${what}.element`),
    rotationDrawingFromLocal: matrixRows(field(value, rotationKey, what), `${what}.${rotationKey}`),
    originInDrawingFrameMeters: vector(field(value, 'origin_in_drawing_frame_meters', what), `${what}.origin_in_drawing_frame_meters`),
  };
}

function joint(value: unknown, what: string): JointDrawing {
  return {
    element: readElement(field(value, 'element', what), `${what}.element`),
    locationInDrawingFrameMeters: vector(field(value, 'location_in_drawing_frame_meters', what), `${what}.location_in_drawing_frame_meters`),
  };
}

/** The latest mechanically valid preview, or null until one is available. */
export function readPreview(result: unknown): Preview | null {
  const preview = field(result, 'preview', 'get_preview');
  if (preview === null) {
    return null;
  }
  const drawings = (key: string) => list(field(preview, key, 'preview'), `preview.${key}`);
  const pose = (frame: unknown) => ({
    rotation: matrixRows(field(frame, 'rotation', 'path frame'), 'path rotation'),
    origin: vector(field(frame, 'origin', 'path frame'), 'path origin'),
  });
  return {
    projectRevision: number(field(preview, 'project_revision', 'preview'), 'preview.project_revision'),
    gridFrame: nullable(field(preview, 'grid_frame', 'preview'), (frame) => ({
      rotation: matrixRows(field(frame, 'rotation', 'grid frame'), 'grid frame.rotation'),
      origin: vector(field(frame, 'origin', 'grid frame'), 'grid frame.origin'),
      gridTitle: readTitle(field(frame, 'grid_title', 'grid frame'), 'grid frame.grid_title'),
    })),
    pathFrames: drawings('path_frames').map(pose),
    pathExtensionLengths: numericPair(field(preview, 'path_extension_lengths_meters', 'preview'), 'path extensions'),
    sweptSections: drawings('swept_sections').map((section) => polyline(section, 'swept section')),
    sectionFrames: drawings('section_frames').map((path) => list(path, 'section frames').map(pose)),
    rigidBodies: drawings('rigid_bodies').map((body) => ({
      ...posed(body, 'rotation_drawing_from_body', 'rigid body drawing'),
      centerOfMassInDrawingFrameMeters: vector(field(body, 'center_of_mass_in_drawing_frame_meters', 'rigid body drawing'),
        'rigid body drawing.center_of_mass_in_drawing_frame_meters'),
    })),
    fixedFrames: drawings('fixed_frames').map((frame) => posed(frame, 'rotation_drawing_from_frame', 'fixed frame drawing')),
    revoluteJoints: drawings('revolute_joints').map((revolute) => ({
      ...joint(revolute, 'revolute joint drawing'),
      axisInDrawingFrame: vector(field(revolute, 'axis_in_drawing_frame', 'revolute joint drawing'), 'revolute joint drawing.axis_in_drawing_frame'),
    })),
    ballRpyJoints: drawings('ball_rpy_joints').map((ball) => joint(ball, 'ball-RPY joint drawing')),
    weldJoints: drawings('weld_joints').map((weld) => joint(weld, 'weld joint drawing')),
    forceElements: drawings('force_elements').map((force) => ({
      element: readElement(field(force, 'element', 'force element drawing'), 'force element drawing.element'),
      isConstraint: truth(field(force, 'is_constraint', 'force element drawing'), 'force element drawing.is_constraint'),
      referenceEndInDrawingFrameMeters: vector(
        field(force, 'reference_end_in_drawing_frame_meters', 'force element drawing'),
        'force element drawing.reference_end_in_drawing_frame_meters',
      ),
      oppositeEndInDrawingFrameMeters: vector(
        field(force, 'opposite_end_in_drawing_frame_meters', 'force element drawing'),
        'force element drawing.opposite_end_in_drawing_frame_meters',
      ),
    })),
    wheels: drawings('wheels').map((wheel) => ({
      element: readElement(field(wheel, 'element', 'wheel drawing'), 'wheel drawing.element'),
      wheelBody: readElement(field(wheel, 'wheel_body', 'wheel drawing'), 'wheel drawing.wheel_body'),
      datumInDrawingFrameMeters: vector(field(wheel, 'datum_in_drawing_frame_meters', 'wheel drawing'), 'wheel drawing.datum_in_drawing_frame_meters'),
      outwardSpinAxisInDrawingFrame: vector(field(wheel, 'outward_spin_axis_in_drawing_frame', 'wheel drawing'), 'wheel drawing.outward_spin_axis_in_drawing_frame'),
      nominalRollingRadiusMeters: number(field(wheel, 'nominal_rolling_radius_meters', 'wheel drawing'), 'wheel drawing.nominal_rolling_radius_meters'),
    })),
  };
}

/** One string per element, for maps and deep links: kinds hold no colon, so the first colon separates. */
export function elementKey(element: ElementReference): string {
  return `${element.kind}:${element.name}`;
}

export function sameElement(a: ElementReference | null, b: ElementReference | null): boolean {
  return a !== null && b !== null && a.kind === b.kind && a.name === b.name;
}

/** The element selected by this subject, if any. */
export function subjectElement(subject: PropertySubject | null): ElementReference | null {
  return subject !== null && 'element' in subject ? subject.element : null;
}

export function sameSubject(a: PropertySubject | null, b: PropertySubject | null): boolean {
  if (a === null || b === null) return false;
  if ('element' in a) return 'element' in b && sameElement(a.element, b.element);
  if ('instance' in a) return 'instance' in b && a.instance === b.instance;
  if ('settings' in a) return 'settings' in b && a.settings === b.settings;
  return 'sequence' in b && a.sequence.group === b.sequence.group && a.sequence.table === b.sequence.table && a.sequence.index === b.sequence.index;
}

/** Stable keys for named subjects and indexed rows. */
export function subjectKey(subject: PropertySubject): string {
  if ('instance' in subject) return `instance/${subject.instance}`;
  if ('sequence' in subject) return `sequence/${subject.sequence.group}/${subject.sequence.table}/${subject.sequence.index ?? ''}`;
  return 'element' in subject ? `element/${elementKey(subject.element)}` : `settings/${subject.settings}`;
}

export interface SequenceTable {
  location: SequenceLocation;
  title: BilingualTitle;
  columns: { title: BilingualTitle; unit: string }[];
  rows: { subject: PropertySubject; label: string; cells: (number | BilingualTitle | null)[] }[];
  choices: { value: string; title: BilingualTitle }[];
}

export function readSequenceTable(result: unknown): SequenceTable {
  const data = field(result, 'sequence_table', 'get_properties');
  const title = readTitle(field(data, 'title', 'sequence table'), 'sequence table');
  const subject = readSubject(field(data, 'subject', 'sequence table'), 'table subject');
  if (!('sequence' in subject) || subject.sequence.index !== null) throw new Error('invalid table subject');
  const columns = list(field(data, 'columns', 'sequence table'), 'columns').map((column) => {
    const property = propertyDescription(column);
    if (property.valueKind !== 'number' && property.valueKind !== 'token') throw new Error('invalid column kind');
    return { property, title: property.title, unit: text(field(column, 'unit', property.name), property.name) };
  });
  const rows = list(field(data, 'rows', 'sequence table'), 'rows').map((row, index) => {
    const target = readSubject(field(row, 'subject', 'row'), 'row subject');
    if (!sameSubject(target, { sequence: { ...subject.sequence, index } })) throw new Error('invalid table row subject');
    const values = list(field(row, 'cells', 'row'), 'row cells');
    if (values.length !== columns.length) throw new Error('table row has the wrong number of cells');
    const cells = values.map((value, i) => nullable(value, (entry) => {
      const p = columns[i]!.property;
      if (p.valueKind === 'number') return number(entry, p.name);
      const token = text(entry, p.name);
      const title = p.choiceTitles[token];
      if (!p.choices.includes(token) || !title) throw new Error('unknown table cell choice');
      return title;
    }));
    return { subject: target, label: choiceText(field(row, 'label', 'row'), 'row label'), cells };
  });
  const choices = list(field(data, 'insert_choices', 'sequence table'), 'insert choices').map((entry) => ({
    value: choiceText(field(entry, 'value', 'choice'), 'choice'), title: readTitle(field(entry, 'title', 'choice'), 'choice'),
  }));
  if (choices.length === 0) throw new Error('missing table insert choices');
  return { location: subject.sequence, title, columns, rows, choices };
}

export type PlotRange = [number, number];

function numericPair(value: unknown, what: string): [number, number] {
  const pair = list(value, what);
  if (pair.length !== 2) throw new Error(`invalid ${what}: expected two coordinates`);
  return [number(pair[0], what), number(pair[1], what)];
}

function polyline(value: unknown, what: string): [number, number][] {
  return list(value, what).map((point) => numericPair(point, what));
}

export interface TimeCurvePlot {
  values: PlotRange[];
  nodes: PlotRange[];
  derivativeSegments: PlotRange[][];
  derivativeEndpoints: PlotRange[];
}

export function readTimeCurvePlot(result: unknown): TimeCurvePlot {
  const part = (name: string) => field(result, name, 'preview_time_value');
  return {
    values: polyline(part('values'), 'time curve'),
    nodes: polyline(part('nodes'), 'time nodes'),
    derivativeSegments: list(part('derivative_segments'), 'derivative segments').map((line) => polyline(line, 'derivative')),
    derivativeEndpoints: polyline(part('derivative_endpoints'), 'one-sided derivatives'),
  };
}

interface PlotAxis { title: BilingualTitle; unit: string }
export interface SequencePlot {
  horizontal: PlotAxis;
  vertical: PlotAxis;
  parameter: PlotAxis;
  range: PlotRange;
  equalScale: boolean;
  note: BilingualTitle | null;
  curves: { title: BilingualTitle; points: PlotRange[] }[];
}

export function readPlotSubject(result: unknown): PropertySubject | null {
  return typeof result === 'object' && result !== null && 'plot_subject' in result
    ? readSubject(result.plot_subject, 'plot subject') : null;
}

export function readSequencePlot(result: unknown): SequencePlot | null {
  return nullable(field(result, 'plot', 'get_plot'), (plot) => {
    const axis = (key: string): PlotAxis => {
      const value = field(plot, key, 'plot');
      if (field(value, 'value_kind', key) !== 'number') throw new Error('invalid plot axis kind');
      return { title: readTitle(field(value, 'title', key), key), unit: text(field(value, 'unit', key), key) };
    };
    const curves = list(field(plot, 'curves', 'plot'), 'curves').map((curve) => ({
      title: readTitle(field(curve, 'title', 'curve'), 'curve'),
      points: polyline(field(curve, 'points', 'curve'), 'plot coordinates'),
    }));
    const range = numericPair(field(plot, 'range', 'plot'), 'plot range');
    if (range[0] >= range[1] || !curves.length) {
      throw new Error('invalid plot extent or empty curve');
    }
    return { horizontal: axis('horizontal'), vertical: axis('vertical'), parameter: axis('parameter'),
      note: nullable(field(plot, 'note', 'plot'), (note) => readTitle(note, 'plot note')),
      range, equalScale: truth(field(plot, 'equal_scale', 'plot'), 'equal_scale'), curves };
  });
}
