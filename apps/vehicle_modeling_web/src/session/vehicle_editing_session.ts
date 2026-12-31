import type { ProjectStartingPoint } from '../service/fetch_project_starting_points.ts';
import { treeHasSubject } from '../service/find_model_tree_rows.ts';
import type { SendCommand } from '../service/modeling_server_command_channel.ts';
import type { ProjectJob } from '../service/project_job.ts';
import {
  readAttachment,
  readSequenceTable,
  readSequencePlot,
  readPlotSubject,
  type SequenceTable,
  type SequenceLocation,
  type PlotRange,
  readCheckReport,
  readCommandReport,
  readCreatedElement,
  readEditedSubject,
  readElementKinds,
  readModelTree,
  readOutline,
  readPreview,
  readProperties,
  readSelectionProperties,
  type DefinitionChoices,
  type DefinitionReference,
  type RemovableSubject,
  readRemovalConsequences,
  readRemovedElements,
  readServiceSessionDescription,
  readVehicleProjectNames,
  readVisualGeometry,
  type VisualGeometry,
  sameSubject,
  subjectElement,
  type Accepted,
  type Attachment,
  type AttachmentSetting,
  type BilingualTitle,
  type CommandReportLine,
  type CheckReport,
  type CreationOffer,
  type CurvePoint,
  type ReferenceNumberRow,
  type ElementKindDescription,
  type ElementReference,
  type ModelTreeNode,
  type Outline,
  type Preview,
  type PropertyReading,
  type PropertySubject,
  type Refusal,
  type RotationByAngles,
  type SessionAfterCommand,
  type Vector3,
  type VehicleProjectFile,
} from '../service/vehicle_modeling_service_protocol.ts';

// The editing session as the interface shows it. The service's project is the
// only editable truth: this holds the service's latest answers, beside the
// visual definition the vehicle is drawn with, and every accepted command is
// followed by reading again what the interface shows. Actions run one after
// another in the order they are asked for, so each one starts from the state
// the previous one left. From the moment an open is asked for until it has
// finished, nothing asked for against the shown project is sent: it would
// reach the project being opened instead.
//
// The session starts from what the service has open: an open session is
// resumed as it stands, so that reloading the page loses nothing, and a link
// to a starting point or a project is followed only when nothing is open. A
// new project starts from a starting point, by the command the server gives
// with it, and has no project file until it is saved as one. Opening anything
// while the project has unsaved changes asks first. Save writes to the project
// file the session is associated with; without one it is Save as, which lists
// the folder of projects just before saving and asks before replacing another
// project. The folder is a string from the server, handed to the service as it
// is: which file a project is and whether a name is acceptable, the service
// says.
//
// What is selected is a subject: an element, or settings that are not an
// element. The selection stays true to the project: after every edit, undo,
// redo or Save as the model tree is read again, a selection the tree no longer
// has is dropped, a renamed element follows its new name, and selected
// settings stay selected. Nothing is ever asked about a subject the tree does
// not have. A rename changes the name every other edit of the element is sent
// under, so from the moment it is asked for until it is answered the session
// says the element is being renamed, and the element's other properties take
// no input. Every removal says what it takes and waits to be confirmed.
//
// An element that is attached, a rigid body, is read with its attachment: how
// it is held and what can be changed. Changing it is one edit, asked for from
// the selected body or from a row's "+" that attaches one of the bodies it
// lists; the selection stays where it was. A body is created with its
// attachment.

/** Identifies one opening of a project; stable while its contents are edited. */
export type OpenedVehicle = symbol;

/**
 * What can be opened: a new project from a starting point, by the command the
 * server gives with it, or a project saved in the folder of projects.
 */
export type OpenChoice = { source: 'starting_point'; startingPoint: ProjectStartingPoint } | { source: 'vehicle_project' | 'file'; name: string };

export function openChoiceSource(choice: OpenChoice): string {
  return `open:${choice.source}:${choice.source === 'starting_point' ? choice.startingPoint.name : choice.name}`;
}

/** A link the page was opened with: followed only when nothing is open. */
export interface StartLink {
  open: OpenChoice;
  /** The element to select once it is open. */
  select: ElementReference | null;
}

/** Save as, while its dialog is shown. */
export interface SaveAsDialog {
  /** The name the dialog holds: the project's own at first, then the one last asked for. */
  name: string;
  /** The name is another project in the folder, which saving would replace: the dialog asks first. */
  replaceQuestion: boolean;
  /** The service's refusal of the name or of the folder, shown at the field. */
  refusal: string | null;
  /** The listing of the folder or the save is on its way. */
  saving: boolean;
}

/** A check report with the revision it was made at. */
export interface CheckOutcome {
  revision: number;
  report: CheckReport;
}

/** A value as set_property and add_element take it, of the property's value kind; null names none where a reference is optional. */
export type EditValue = number | Vector3 | string | null | RotationByAngles
  | readonly CurvePoint[] | readonly ReferenceNumberRow[];

export interface EditRefusal {
  subject: PropertySubject;
  property: string;
  value: EditValue;
  message: string;
}

/** Sets one property of a subject; resolves to whether the service accepted the edit. */
export type SetProperty = (subject: PropertySubject, property: string, value: EditValue) => Promise<boolean>;

export interface AppliedCommand {
  revision: number;
  report: CommandReportLine[];
}

export type JobAction = { command: 'start_job' } | { command: 'cancel_job' | 'clear_job'; job_id: number };

export type ReviewedAction = 'attach_world_hinge' | 'simulate_joint';
type ActionDetails = {
  joint: ElementReference; before: string; after: string; description: string; edits: number;
  duration?: number; interval?: number; raw?: number; samples?: number;
};

/** A creation from a row's "+": the row, the kinds it offers, and the one chosen, whose form is shown. */
export interface ElementCreation {
  /** A fresh form each time "+" is pressed, even for the same row and kind. */
  id: number;
  row: ModelTreeNode;
  kinds: ElementKindDescription[];
  /** Null while several kinds are offered and none is chosen yet. */
  chosen: CreationOffer | null;
}

/** A body whose attachment is being changed: its attachment as read then, and the properties of the joint it hangs on, if any. */
export interface BodyToAttach {
  element: ElementReference;
  attachment: Attachment;
  jointProperties: PropertyReading[];
}

type AttachingRow = { rowKey: string; bodies: ElementReference[] };

/**
 * A body's properties start with that body. A tree row first asks which of
 * its bodies to attach, then keeps that body for the rest of the edit.
 */
export type AttachmentChange = (
  | { body: null; fromRow: AttachingRow }
  | { body: BodyToAttach; fromRow: AttachingRow | null }
) & { refusal: Refusal | null };

/** A removal waiting for the user to confirm it. */
export type PendingRemoval = RemovableSubject & {
  /** Elements removed in outline order, including the subject when it is an element. */
  removedElements: ElementReference[];
  note?: BilingualTitle;
}

export interface SessionState {
  /** The service has been asked what is open; until then nothing is shown as open or as closed. */
  started: boolean;
  /** The folder of projects as the server named it; null until the start. */
  vehicleProjectsDirectory: string | null;
  /** The projects in the folder as listed last; null until listed. */
  vehicleProjects: string[] | null;
  /** Null while no vehicle is open. */
  vehicle: OpenedVehicle | null;
  visualGeometry: VisualGeometry | null;
  /** The project file the session is associated with: the one it was opened from or last saved as. */
  vehicleProjectFile: VehicleProjectFile | null;
  sourceFile: string | null;
  modelOnly: boolean;
  /** The project differs from the state it was last saved in or, before any save, the state it was opened in. */
  hasUnsavedChanges: boolean;
  revision: number;
  canUndo: boolean;
  canRedo: boolean;
  outline: Outline | null;
  /** The model tree as the service describes the project; null while no vehicle is open. */
  modelTree: ModelTreeNode[] | null;
  /** Every element kind with its title and properties, as the service describes them; empty while no vehicle is open. */
  elementKinds: ElementKindDescription[];
  check: CheckOutcome | null;
  /** The server's latest job, including one started before this page was opened. */
  job: ProjectJob | null;
  jobActionPending: boolean;
  /** The most recent mechanical preview; older than the project when its revision is lower. */
  preview: Preview | null;
  selection: PropertySubject | null;
  selectionNote: BilingualTitle | null;
  /** The selection's properties at the current revision; empty without a selection. */
  properties: PropertyReading[];
  canRemove: boolean;
  definitions: (DefinitionChoices & { owner: string }) | null;
  sequenceTable: SequenceTable | null;
  plotSubject: PropertySubject | null;
  /** How the selected element is attached, read with its properties; null for every subject that is not attached. */
  attachment: Attachment | null;
  /** The creation the property panel shows independently of the current selection. */
  creation: ElementCreation | null;
  /** A change of how a body is attached, while it is being asked for. */
  attachmentChange: AttachmentChange | null;
  /** The element whose rename is on its way to the service; its other properties take no input meanwhile. */
  renaming: ElementReference | null;
  /** A removal waiting to be confirmed. */
  pendingRemoval: PendingRemoval | null;
  /** What the latest removal took, until the next action. */
  removedElements: ElementReference[] | null;
  /** The latest refused edit, until the next edit or open. */
  editRefusal: EditRefusal | null;
  /** The refused command and the control it came from, for the message list and the control's own feedback. */
  commandRefusal: (Refusal & { source: string }) | null;
  /** The server or the service failed; the session cannot be trusted to match the project any more. */
  failure: string | null;
  /** What was asked to be opened last, until no open is left to finish; the shown project takes no actions meanwhile. */
  opening: OpenChoice | null;
  /** The starting points and the projects are shown over the open session, to open another. */
  choosingWhatToOpen: boolean;
  /** A choice to open made while the project has unsaved changes, waiting until they are discarded or kept. */
  pendingOpen: OpenChoice | null;
  saveAs: SaveAsDialog | null;
  /** The start link that was not followed because a session was open, which was resumed instead. */
  linkNotFollowed: OpenChoice | null;
}

const closedSession: SessionState = {
  started: false,
  vehicleProjectsDirectory: null,
  vehicleProjects: null,
  vehicle: null,
  visualGeometry: null,
  vehicleProjectFile: null,
  sourceFile: null,
  modelOnly: false,
  hasUnsavedChanges: false,
  revision: 0,
  canUndo: false,
  canRedo: false,
  outline: null,
  modelTree: null,
  elementKinds: [],
  check: null,
  job: null,
  jobActionPending: false,
  preview: null,
  selection: null,
  selectionNote: null,
  properties: [],
  canRemove: false,
  definitions: null,
  sequenceTable: null, plotSubject: null,
  attachment: null,
  creation: null,
  attachmentChange: null,
  renaming: null,
  pendingRemoval: null,
  removedElements: null,
  editRefusal: null,
  commandRefusal: null,
  failure: null,
  opening: null,
  choosingWhatToOpen: false,
  pendingOpen: null,
  saveAs: null,
  linkNotFollowed: null,
};

// Browsing clears transient selection feedback. An edit form ends only on
// success, cancellation, a new form or navigation to a check message.
const noEditForm = { creation: null, attachmentChange: null, definitions: null };
const clearedFeedback: Pick<SessionState, 'pendingRemoval' | 'removedElements' | 'commandRefusal' | 'selectionNote'> = {
  selectionNote: null,
  pendingRemoval: null,
  removedElements: null,
  commandRefusal: null,
};
const clearedPanel = { ...clearedFeedback, ...noEditForm };

function refusedCommand(source: string, refusal: Refusal) {
  return { commandRefusal: { ...refusal, source }, editRefusal: null };
}

export type CheckStatus = 'passed' | 'failed' | 'not_checked';

/** The status of the current revision: a check of an earlier revision does not count. */
export function checkStatus(state: SessionState): CheckStatus {
  if (state.check === null || state.check.revision !== state.revision) {
    return 'not_checked';
  }
  return state.check.report.passed ? 'passed' : 'failed';
}

/** The preview shows an older project than the current revision. */
export function previewIsStale(state: SessionState): boolean {
  return state.preview !== null && state.preview.projectRevision < state.revision;
}

export class VehicleEditingSession {
  private current: SessionState = closedSession;
  private readonly listeners = new Set<() => void>();
  private actions: Promise<void> = Promise.resolve();
  private nextCreationId = 0;
  /** Opens asked for and not yet finished. */
  private pendingOpens = 0;
  private startAsked = false;
  private readonly send: SendCommand;

  constructor(send: SendCommand) {
    this.send = send;
  }

  get state(): SessionState {
    return this.current;
  }

  readonly subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  /**
   * Starts from what the service has open, once: an open session is resumed
   * as it stands, with nothing selected, and the link is not followed; only
   * when nothing is open is the folder of projects listed and the link
   * followed.
   */
  start(vehicleProjectsDirectory: string, link: StartLink | null): Promise<void> {
    if (this.startAsked) {
      return Promise.resolve();
    }
    this.startAsked = true;
    this.publish({ vehicleProjectsDirectory });
    return this.enqueue(async () => {
      const described = readServiceSessionDescription((await this.accepted('get_session')).result);
      await this.readCurrentJob();
      if (described.open) {
        this.publish({ ...(await this.readOpenedProject(described.vehicleProjectFile, described.sourceFile, described.modelOnly)), linkNotFollowed: link?.open ?? null });
        return;
      }
      await this.listVehicleProjects();
      this.publish({ started: true });
      if (link === null) return;
      this.publish({ opening: link.open });
      const opened = await this.openNow(link.open);
      this.publish({ opening: null });
      if (opened && link.select !== null) await this.selectNow({ element: link.select });
    });
  }

  async reviewedAction(command: ReviewedAction, args: Record<string, unknown>, review: boolean, guard: (s: SessionState) => boolean) {
    let result: ActionDetails | { error: string } | undefined;
    await this.enqueueOnShownProject(async () => {
      if (!guard(this.current)) return;
      const answer = await this.send(command, { ...args, revision: this.current.revision, review });
      if (!answer.ok) {
        result = { error: answer.refusal.messageZh ?? answer.refusal.message };
        return;
      }
      result = answer.result as ActionDetails | { error: string };
      if (!review) {
        const updated = await this.readProject(this.current.selection);
        this.publish({ ...clearedPanel, ...updated });
        if (updated.revision !== openSession(answer).revision) result = undefined;
      }
    });
    return result;
  }

  requestJobAction({ command, ...args }: JobAction, guard?: (s: SessionState) => boolean): Promise<void> {
    this.publish({ jobActionPending: true });
    return this.enqueue(async () => {
      if (guard && !guard(this.current)) {
        this.publish({ jobActionPending: false });
        return;
      }
      const answer = await this.send(command, guard ? { ...args, revision: this.current.revision } : args);
      const result = answer.ok
        ? { job: jobFrom(answer), commandRefusal: command === 'clear_job' ? this.current.commandRefusal : null }
        : refusedCommand(command, answer.refusal);
      this.publish({ ...result, jobActionPending: false });
    });
  }

  refreshRunningJob(): Promise<void> {
    return this.enqueue(async () => {
      if (this.current.job?.status === 'running') await this.readCurrentJob();
    });
  }

  private async readCurrentJob(): Promise<void> {
    this.publish({ job: jobFrom(await this.accepted('get_job')) });
  }

  /**
   * Starts a new project from a starting point, or opens a saved project.
   * While the project has unsaved changes nothing is opened: the choice waits
   * until the changes are discarded or kept.
   */
  open(choice: OpenChoice): Promise<void> {
    return this.openUnlessChangesAreUnsaved(choice, false);
  }

  /** Opens the choice that waited, and the unsaved changes are lost. */
  discardChangesAndOpen(): Promise<void> {
    const choice = this.current.pendingOpen;
    if (choice === null) {
      return Promise.resolve();
    }
    this.publish({ pendingOpen: null });
    return this.openUnlessChangesAreUnsaved(choice, true);
  }

  /** Forgets the choice that waited and goes back to the project, which stays as it is. */
  keepEditing(): void {
    this.publish({ pendingOpen: null, choosingWhatToOpen: false });
  }

  /** Shows the starting points and the projects over the open session, the folder listed again. */
  showOpenChoices(): Promise<void> {
    this.publish({ choosingWhatToOpen: true, commandRefusal: null });
    return this.enqueueOnShownProject(() => this.listVehicleProjects());
  }

  /** Goes back to the open session without opening anything. */
  leaveOpenChoices(): void {
    this.publish({ choosingWhatToOpen: false, pendingOpen: null });
  }

  /** Writes the project to the file the session is associated with; without one, shows the Save as dialog. */
  save(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      if (this.current.vehicle === null) return;
      if (this.current.vehicleProjectFile === null && this.current.sourceFile === null) {
        this.publish({ saveAs: this.newSaveAsDialog() });
        return;
      }
      const answer = await this.send('save_vehicle_project');
      if (!answer.ok) {
        this.publish(refusedCommand('save_vehicle_project', answer.refusal));
        return;
      }
      const updated = openSession(answer).revision === this.current.revision ? envelope(answer) :
        await this.readProject(this.current.selection);
      this.publish({ ...updated, commandRefusal: null });
    });
  }

  /** Shows the Save as dialog, holding the project's name when the session has a file. */
  startSaveAs(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      if (this.current.vehicle !== null) this.publish({ saveAs: this.newSaveAsDialog() });
    });
  }

  cancelSaveAs(): void {
    this.publish({ saveAs: null });
  }

  /** Answers the question about replacing another project with no: the dialog takes a name again. */
  chooseAnotherName(): void {
    const dialog = this.current.saveAs;
    if (dialog !== null) this.publish({ saveAs: { ...dialog, replaceQuestion: false } });
  }

  /**
   * Saves the project as the named project of the folder. The folder is
   * listed just before: a name that is another project there is asked about
   * first, unless replacing it is the answer this call carries. A refusal is
   * kept at the dialog with the name. After saving, the session is associated
   * with the new file and shows the project under its new name.
   */
  saveAs(name: string, replacingAnotherProject: boolean): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      if (this.current.saveAs === null) return;
      const directory = this.projectsDirectory();
      const dialog = (changes: Partial<SaveAsDialog>): Partial<SessionState> => ({ saveAs: { name, replaceQuestion: false, refusal: null, saving: false, ...changes } });
      this.publish(dialog({ saving: true }));
      if (!replacingAnotherProject) {
        const listed = await this.send('list_vehicle_projects', { directory });
        if (!listed.ok) {
          this.publish(dialog({ refusal: listed.refusal.message }));
          return;
        }
        const vehicleProjects = readVehicleProjectNames(listed.result);
        const ownFile = this.current.vehicleProjectFile;
        const another = vehicleProjects.includes(name) && !(ownFile !== null && ownFile.directory === directory && ownFile.name === name);
        this.publish({ vehicleProjects, ...(another ? dialog({ replaceQuestion: true }) : {}) });
        if (another) return;
      }
      const saved = await this.send('save_vehicle_project_as', { directory, name });
      if (!saved.ok) {
        this.publish(dialog({ refusal: saved.refusal.message }));
        return;
      }
      // Saving as renamed the vehicle, which is one more revision: check, draw and outline it again.
      this.publish({ ...(await this.readProject(this.current.selection)), vehicleProjectFile: { directory, name }, sourceFile: null, saveAs: null, commandRefusal: null });
      await this.listVehicleProjects();
    });
  }

  /** Include any field committed on blur before capturing a workspace snapshot. */
  afterPendingActions(): Promise<void> {
    return this.actions;
  }

  /** Read an object's properties without changing the selection or closing a form. */
  async inspect(subject: PropertySubject) {
    let reading: ReturnType<typeof readSelectionProperties> | undefined;
    await this.enqueueOnShownProject(async () => {
      if (!treeHasSubject(this.current.modelTree, subject)) return;
      const answer = await this.send('get_properties', { subject });
      if (answer.ok) reading = readSelectionProperties(answer.result);
    });
    return reading;
  }

  /** Selects a subject and reads its properties; a subject the tree does not have leaves nothing selected. */
  select(subject: PropertySubject | null, source: 'browse' | 'check' = 'browse', guard?: (state: SessionState) => boolean): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      if (!guard || guard(this.current)) await this.selectNow(subject, source);
    });
  }

  /** Shows what a row's "+" offers instead of the selection: its one kind's form, or a choice between its kinds. */
  startCreation(row: ModelTreeNode): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const kinds = readElementKinds((await this.accepted('describe_element_kinds', { owner: row.owner })).result);
      const creation = { id: this.nextCreationId++, row, kinds, chosen: row.creates.length === 1 ? row.creates[0]! : null };
      this.publish({ ...clearedPanel, selection: null, properties: [], canRemove: false, sequenceTable: null, plotSubject: null, attachment: null, creation });
    });
  }

  /** Asks how the selected body is to be attached instead; the joint it hangs on is read, for a new joint to start from. */
  startChangingAttachment(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const element = subjectElement(this.current.selection);
      const attachment = this.current.attachment;
      if (element === null || attachment === null) return;
      this.publish({ ...clearedPanel, attachmentChange: { fromRow: null, body: await this.bodyToAttach(element, attachment), refusal: null } });
    });
  }

  /** Shows a row's "+" that attaches one of the bodies it lists, which is chosen first; the selection stays. */
  startAttaching(rowKey: string, bodies: readonly ElementReference[]): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      this.publish({ ...clearedPanel, attachmentChange: { fromRow: { rowKey, bodies: [...bodies] }, body: null, refusal: null } });
    });
  }

  /** Chooses which of the row's bodies to attach; how it is attached now is read. */
  chooseBodyToAttach(element: ElementReference): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const change = this.current.attachmentChange;
      if (change === null || !treeHasSubject(this.current.modelTree, { element })) return;
      const attachment = readAttachment((await this.accepted('get_properties', { subject: { element } })).result);
      if (attachment === null) throw new Error(`the modelling service states no attachment for '${element.name}', which a row offers to attach`);
      this.publish({ attachmentChange: { ...change, body: await this.bodyToAttach(element, attachment), refusal: null } });
    });
  }

  cancelForm(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      this.publish(noEditForm);
    });
  }

  /**
   * Sets how the body being changed is attached, as one edit. Resolves to
   * whether the service accepted it; a refusal stays with the change. The
   * selection stays where it was.
   */
  setAttachment(setting: AttachmentSetting): Promise<boolean> {
    let accepted = false;
    return this.enqueueOnShownProject(async () => {
      const change = this.current.attachmentChange;
      if (change === null || change.body === null) return;
      const answer = await this.send('set_attachment', { body: change.body.element, attachment: setting });
      if (!answer.ok) {
        this.publish({ attachmentChange: { ...change, refusal: answer.refusal } });
        return;
      }
      const { note } = answer.result as { note?: BilingualTitle };
      this.publish({
        ...clearedPanel,
        ...(await this.readProject(this.current.selection)),
        selectionNote: note ?? null,
      });
      accepted = true;
    }).then(() => accepted);
  }

  /** Chooses which of the offered kinds to create; its form is shown. */
  chooseCreationOffer(offer: CreationOffer): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const creation = this.current.creation;
      if (creation !== null) this.publish({ creation: { ...creation, chosen: offer } });
    });
  }

  /**
   * Creates an element, with its attachment when its kind is attached, and
   * selects it. Resolves to the service's refusal, or to null once the element
   * is created (or when nothing was sent, because a vehicle is opening).
   */
  createElement(kind: string, name: string, properties: Readonly<Record<string, EditValue>>, attachment: AttachmentSetting | null): Promise<Refusal | null> {
    const owner = this.current.creation?.row.owner;
    let refusal: Refusal | null = null;
    return this.enqueueOnShownProject(async () => {
      const answer = await this.send('add_element', { kind, name, properties, ...(owner && { owner }), ...(attachment && { attachment }) });
      if (!answer.ok) {
        refusal = answer.refusal;
        return;
      }
      this.publish({ ...clearedPanel, ...(await this.readProject({ element: readCreatedElement(answer.result) })) });
    }).then(() => refusal);
  }

  /**
   * Resolves to whether the service accepted the edit. A renamed selection
   * stays selected under its new name; until the rename is answered the
   * element is being renamed.
   */
  setProperty(subject: PropertySubject, property: string, value: EditValue, guard?: (state: SessionState) => boolean): Promise<boolean> {
    let accepted = false;
    const element = subjectElement(subject);
    const renames = this.pendingOpens === 0 && element !== null && this.isOwnName(element.kind, property);
    if (renames) this.publish({ renaming: element });
    return this.enqueueOnShownProject(async () => {
      // Check a deferred proposal here, after all edits that were already queued.
      if (guard && !guard(this.current)) return;
      if (!treeHasSubject(this.current.modelTree, subject)) return;
      const answer = await this.send('set_property', { subject, property, value });
      if (!answer.ok) {
        this.publish({ editRefusal: { subject, property, value, message: answer.refusal.message }, commandRefusal: null });
        return;
      }
      const selection = sameSubject(this.current.selection, subject) ? readEditedSubject(answer.result) : this.current.selection;
      this.publish({ ...clearedFeedback, ...(await this.readProject(selection)), editRefusal: null });
      accepted = true;
    }).then(() => {
      if (renames) this.publish({ renaming: null });
      return accepted;
    });
  }

  startAddingInstance(owner = ''): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const answer = await this.accepted('list_definitions', { directory: this.projectsDirectory() });
      this.publish({ ...clearedPanel, definitions: { ...(answer.result as DefinitionChoices), owner } });
    });
  }

  addInstance(name: string, definition: DefinitionReference): Promise<Refusal | null> {
    const owner = this.current.definitions!.owner;
    let refusal: Refusal | null = null;
    return this.enqueueOnShownProject(async () => {
      const answer = await this.send('add_instance', { name, definition, ...(owner && { owner }) });
      if (!answer.ok) {
        refusal = answer.refusal;
        return;
      }
      const { note } = answer.result as { note?: BilingualTitle };
      this.publish({ ...clearedPanel, ...(await this.readProject(readEditedSubject(answer.result))), selectionNote: note ?? null });
    }).then(() => refusal);
  }

  /** Asks the service what removing the element would take; the removal then waits for confirmRemoval or cancelRemoval. */
  requestRemoval(subject: RemovableSubject): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      if (!treeHasSubject(this.current.modelTree, subject)) return;
      const answer = await this.send('get_removal_consequences', 'instance' in subject ? { subject } : subject);
      if (!answer.ok) {
        this.publish({ ...clearedFeedback, ...refusedCommand('get_removal_consequences', answer.refusal) });
        return;
      }
      this.publish({ ...clearedFeedback, pendingRemoval: { ...subject, ...readRemovalConsequences(answer.result) } });
    });
  }

  confirmRemoval(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const pending = this.current.pendingRemoval;
      if (pending === null) return;
      const answer = await this.send('remove_element', 'instance' in pending ? { subject: { instance: pending.instance } } : { element: pending.element });
      if (!answer.ok) {
        this.publish({ ...clearedFeedback, ...refusedCommand('remove_element', answer.refusal) });
        return;
      }
      const removedElements = readRemovedElements(answer.result);
      const selection = sameSubject(this.current.selection, pending) ? null : this.current.selection;
      this.publish({ ...clearedFeedback, ...(await this.readProject(selection)), removedElements });
    });
  }

  cancelRemoval(): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      this.publish({ pendingRemoval: null });
    });
  }

  async undo(): Promise<void> {
    await this.applyCommand('undo');
  }

  async redo(): Promise<void> {
    await this.applyCommand('redo');
  }

  /** Forgets the latest refused edit, once its field is reverted. */
  dismissEditRefusal(): void {
    this.publish({ editRefusal: null });
  }

  /** Whether the kind's property is its elements' own name, as the service describes it. */
  private isOwnName(kind: string, property: string): boolean {
    const described = this.current.elementKinds.find((each) => each.kind === kind)?.properties.find((each) => each.name === property);
    return described?.valueKind === 'element_name';
  }

  private projectsDirectory(): string {
    const directory = this.current.vehicleProjectsDirectory;
    if (directory === null) {
      throw new Error('the session has not started, so it knows no folder of projects');
    }
    return directory;
  }

  private newSaveAsDialog(): SaveAsDialog {
    return { name: this.current.vehicleProjectFile?.name ?? '', replaceQuestion: false, refusal: null, saving: false };
  }

  private openUnlessChangesAreUnsaved(choice: OpenChoice, discardingChanges: boolean): Promise<void> {
    if (this.current.failure !== null) {
      return Promise.resolve();
    }
    this.pendingOpens += 1;
    this.publish({ opening: choice });
    return this.enqueue(async () => {
      try {
        // Decided here, after everything asked for before: an edit on its way counts.
        if (!discardingChanges && this.current.vehicle !== null && this.current.hasUnsavedChanges) {
          this.publish({ pendingOpen: choice });
          return;
        }
        await this.openNow(choice);
      } finally {
        this.pendingOpens -= 1;
        this.publish({ opening: this.pendingOpens > 0 ? this.current.opening : null });
      }
    });
  }

  /** Opens the choice; resolves to whether it opened. A refused open keeps the session that was open. */
  private async openNow(choice: OpenChoice): Promise<boolean> {
    const file = choice.source === 'vehicle_project' ? { directory: this.projectsDirectory(), name: choice.name } : null;
    // A starting point opens by the command the server gives with it, as given: a new project without a file.
    const args = choice.source === 'file' ? { file: choice.name } : { ...file };
    const opened =
      choice.source === 'starting_point' ? await this.send(choice.startingPoint.openCommand, choice.startingPoint.openArguments) : await this.send('open_vehicle_project', args);
    if (!opened.ok) {
      this.publish(refusedCommand(openChoiceSource(choice), opened.refusal));
      return false;
    }
    const document = opened.result as { source_file?: string; model_only?: boolean };
    this.publish(await this.readOpenedProject(file, document.source_file, document.model_only));
    return true;
  }

  private async readOpenedProject(vehicleProjectFile: VehicleProjectFile | null, sourceFile: string | null = null, modelOnly = false): Promise<SessionState> {
    const elementKinds = readElementKinds((await this.accepted('describe_element_kinds')).result);
    const { vehicleProjectsDirectory, vehicleProjects, opening, job, jobActionPending } = this.current;
    return {
      ...closedSession, started: true, vehicle: Symbol(), elementKinds, sourceFile, modelOnly, vehicleProjectFile,
      vehicleProjectsDirectory, vehicleProjects, opening, job, jobActionPending,
      ...(await this.readProject(null, modelOnly)),
    };
  }

  private async listVehicleProjects(): Promise<void> {
    const listed = await this.send('list_vehicle_projects', { directory: this.projectsDirectory() });
    this.publish(listed.ok ? { vehicleProjects: readVehicleProjectNames(listed.result) } : refusedCommand('list_vehicle_projects', listed.refusal));
  }

  private plotSubjectFrom(result: unknown): PropertySubject | null {
    const plot = readPlotSubject(result);
    return sameSubject(this.current.plotSubject, plot) ? this.current.plotSubject : plot;
  }

  private async selectNow(subject: PropertySubject | null, source: 'browse' | 'check' = 'browse'): Promise<void> {
    const cleared = source === 'check' ? clearedPanel : clearedFeedback;
    if (subject === null || !treeHasSubject(this.current.modelTree, subject)) {
      this.publish({ ...cleared, selection: null, properties: [], canRemove: false, sequenceTable: null, plotSubject: null, attachment: null });
      return;
    }
    const answer = await this.accepted('get_properties', { subject });
    this.publish({
      ...cleared, ...envelope(answer), selection: subject, ...readSelectionProperties(answer.result),
      plotSubject: this.plotSubjectFrom(answer.result),
      sequenceTable: 'sequence' in subject ? readSequenceTable(answer.result) : null,
    });
  }

  /** A body to change the attachment of, with the properties of the joint it hangs on. */
  private async bodyToAttach(element: ElementReference, attachment: Attachment): Promise<BodyToAttach> {
    const jointProperties = attachment.joint === null ? [] : readProperties((await this.accepted('get_properties', { subject: { element: attachment.joint } })).result);
    return { element, attachment, jointProperties };
  }

  async samplePlot(subject: PropertySubject, range: PlotRange | null, samples: number) {
    const answer = await this.accepted('get_plot', { subject, range, samples });
    return readSequencePlot(answer.result);
  }

  editSequence(sequence: SequenceLocation, index: number,
               edit: { operation: 'insert'; choice: string } | { operation: 'move'; to: number } | { operation: 'remove' },
               source: string = edit.operation): Promise<void> {
    return this.enqueueOnShownProject(async () => {
      const answer = await this.send('edit_sequence', { sequence, index, ...edit });
      if (!answer.ok) {
        this.publish({ ...clearedFeedback, ...refusedCommand(source, answer.refusal) });
        return;
      }
      this.publish({ ...clearedFeedback, ...(await this.readProject(readEditedSubject(answer.result))) });
    });
  }

  /** Returns the revision the command applied to the draft and its report, or null if it was not applied. */
  applyCommand(command: string, args: Readonly<Record<string, unknown>> = {}): Promise<AppliedCommand | null> {
    let applied: AppliedCommand | null = null;
    return this.enqueueOnShownProject(async () => {
      const history = command === 'undo' || command === 'redo';
      const selected = this.current.selection;
      const answer = await this.send(command, history && selected ? { subject: selected } : args);
      if (!answer.ok) {
        this.publish({ ...clearedFeedback, ...refusedCommand(command, answer.refusal) });
        return;
      }
      const result = answer.result as { subject?: PropertySubject | null };
      const selection = history && result.subject !== undefined ? result.subject : selected;
      this.publish({ ...clearedFeedback, ...(await this.readProject(selection)),
        ...(history && { editRefusal: null }) });
      applied = { revision: openSession(answer).revision, report: readCommandReport(answer.result) };
    }).then(() => applied);
  }

  /**
   * Everything shown after the project changed: the check and its latest mechanical preview, the
   * outline, the model tree, and the selection's properties when the tree
   * still has the selection.
   */
  private async readAssemblyView() {
    const visualGeometry = readVisualGeometry((await this.accepted('get_visual_geometry')).result);
    const checked = await this.accepted('check');
    const report = readCheckReport(checked.result);
    const preview = readPreview((await this.accepted('get_preview')).result);
    return { visualGeometry, check: { revision: openSession(checked).revision, report }, preview };
  }

  private async readProject(selection: PropertySubject | null, modelOnly = this.current.modelOnly): Promise<Partial<SessionState>> {
    const assembly = modelOnly ? {} : await this.readAssemblyView();
    const outline = readOutline((await this.accepted('get_outline')).result);
    const treed = await this.accepted('get_model_tree');
    const modelTree = readModelTree(treed.result);
    let kept = selection;
    if (kept && !treeHasSubject(modelTree, kept)) {
      const table = 'sequence' in kept ? { sequence: { ...kept.sequence, index: null } } : null;
      kept = table && treeHasSubject(modelTree, table) ? table : null;
    }
    let last = treed;
    let details: Pick<SessionState, 'properties' | 'attachment' | 'canRemove'> =
      { properties: [], attachment: null, canRemove: false };
    if (kept !== null) {
      last = await this.accepted('get_properties', { subject: kept });
      details = readSelectionProperties(last.result);
    }
    return {
      ...envelope(last), ...assembly, outline, modelTree, selection: kept, ...details,
      plotSubject: kept && this.plotSubjectFrom(last.result),
      sequenceTable: kept && 'sequence' in kept ? readSequenceTable(last.result) : null,
    };
  }

  /** A command the service has no reason to refuse; a refusal means the interface and the service disagree. */
  private async accepted(command: string, commandArguments?: Readonly<Record<string, unknown>>): Promise<Accepted> {
    const answer = await this.send(command, commandArguments);
    if (!answer.ok) {
      throw new Error(`the modelling service refused '${command}': ${answer.refusal.message}`);
    }
    return answer;
  }

  /** Queues an action on the shown project, unless a vehicle is opening: then it is not sent at all. */
  private enqueueOnShownProject(action: () => Promise<void>): Promise<void> {
    return this.pendingOpens > 0 ? Promise.resolve() : this.enqueue(action);
  }

  private enqueue(action: () => Promise<void>): Promise<void> {
    const run = this.actions.then(async () => {
      if (this.current.failure !== null) {
        return;
      }
      try {
        await action();
      } catch (error) {
        this.publish({ failure: error instanceof Error ? error.message : String(error), opening: null, jobActionPending: false });
      }
    });
    this.actions = run;
    return run;
  }

  private publish(changes: Partial<SessionState>): void {
    this.current = { ...this.current, ...changes };
    for (const listener of this.listeners) {
      listener();
    }
  }
}

function jobFrom(answer: Accepted): ProjectJob | null {
  return (answer.result as { job: ProjectJob | null }).job;
}

/** The open session an accepted answer describes; an answer that says nothing is open means the service and the interface disagree. */
function openSession(answer: Accepted): SessionAfterCommand {
  if (answer.session === null) {
    throw new Error('the modelling service answered as if no project were open');
  }
  return answer.session;
}

function envelope(answer: Accepted): Pick<SessionState, 'revision' | 'canUndo' | 'canRedo' | 'hasUnsavedChanges'> {
  const { revision, canUndo, canRedo, hasUnsavedChanges } = openSession(answer);
  return { revision, canUndo, canRedo, hasUnsavedChanges };
}
