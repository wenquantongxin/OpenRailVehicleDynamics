import { useCallback, useEffect, useMemo, useState, useSyncExternalStore } from 'react';

import { assignPartsToDrawnBodies } from './scene/vehicle_preview_scene.ts';
import { fetchProjectStartingPoints, type ProjectStartingPoint } from './service/fetch_project_starting_points.ts';
import { fetchVehicleProjectsDirectory } from './service/fetch_vehicle_projects_directory.ts';
import { modelingServerCommandChannel } from './service/modeling_server_command_channel.ts';
import { subjectElement, subjectKey, type AttachmentSetting, type ElementReference, type PropertySubject } from './service/vehicle_modeling_service_protocol.ts';
import { readStartLinkFromPageAddress } from './session/read_start_link_from_page_address.ts';
import { ResultCurvesSession } from './session/result_curves_session.ts';
import { previewIsStale, VehicleEditingSession, type EditValue, type OpenChoice, type StartLink } from './session/vehicle_editing_session.ts';
import { CheckMessageList } from './ui/CheckMessageList.tsx';
import { DiscardUnsavedChangesDialog, LeaveDefinitionDialog } from './ui/DiscardUnsavedChangesDialog.tsx';
import { JobControls } from './ui/JobControls.tsx';

import { editedProjectInSentence, openChoiceInSentence } from './ui/open_choice_and_edited_project_wording.ts';
import { ProjectSaveAsDialog } from './ui/ProjectSaveAsDialog.tsx';
import { ResultPage } from './ui/ResultPage.tsx';
import { SequencePlotView } from './ui/SequencePlotView.tsx';
import { SequenceEditor } from './ui/SequenceEditor.tsx';
import { SelectionPropertyPanel } from './ui/SelectionPropertyPanel.tsx';
import { ServiceMessagesPanel } from './ui/ServiceMessagesPanel.tsx';
import type { PropertyFocusRequest } from './ui/SubjectPropertyList.tsx';

import { VehicleModelingStartPage } from './ui/VehicleModelingStartPage.tsx';
import { VehicleModelingTopBar } from './ui/VehicleModelingTopBar.tsx';
import { AddInstanceDialog } from './ui/AddInstanceDialog.tsx';
import { VehicleModelTree } from './ui/VehicleModelTree.tsx';
import { VehicleModelView } from './ui/VehicleModelView.tsx';

// The modelling interface: top bar, component tree, 3D view, property panel
// and message area around one editing session, which starts from what the
// service has open; the page's link (read_start_link_from_page_address.ts) is
// followed only when nothing is. A link is handled once: the page's address
// drops it, so that a reload resumes the session without it.

const serverOrigin = window.location.origin;

export function VehicleModelingInterface() {
  const send = useMemo(() => modelingServerCommandChannel(serverOrigin), []);
  const session = useMemo(() => new VehicleEditingSession(send), [send]);
  const resultSession = useMemo(() => new ResultCurvesSession(send), [send]);
  const [showingResults, setShowingResults] = useState(false);
  const state = useSyncExternalStore(session.subscribe, () => session.state);
  const [startingPoints, setStartingPoints] = useState<ProjectStartingPoint[] | null>(null);
  const [startupProblem, setStartupProblem] = useState<string | null>(null);
  const [focusRequest, setFocusRequest] = useState<PropertyFocusRequest | null>(null);

  useEffect(() => {
    let superseded = false;
    const start = async (): Promise<void> => {
      const [listed, directory] = await Promise.all([fetchProjectStartingPoints(serverOrigin), fetchVehicleProjectsDirectory(serverOrigin)]);
      if (superseded) return;
      setStartingPoints(listed);
      let link: StartLink | null = null;
      try {
        link = readStartLinkFromPageAddress(new URLSearchParams(window.location.search), listed);
      } catch (error) {
        setStartupProblem(error instanceof Error ? error.message : String(error));
      }
      await session.start(directory, link);
      if (window.location.search !== '') window.history.replaceState(null, '', window.location.pathname);
    };
    start().catch((error: unknown) => {
      if (!superseded) setStartupProblem(error instanceof Error ? error.message : String(error));
    });
    return () => {
      superseded = true;
    };
  }, [session]);

  useEffect(() => {
    if (state.job?.status !== 'running' || state.jobActionPending || state.failure !== null) return;
    const timer = window.setTimeout(() => void session.refreshRunningJob(), 1000);
    return () => window.clearTimeout(timer);
  }, [session, state.job, state.jobActionPending, state.failure]);

  useEffect(() => {
    if (showingResults) return;
    const onKey = (event: KeyboardEvent): void => {
      if (!(event.ctrlKey || event.metaKey) || event.altKey) return;
      const key = event.key.toLowerCase();
      const now = session.state;
      const asking = now.saveAs !== null || now.pendingOpen !== null || now.definitions !== null || now.confirmLeaveDefinition || now.changingDocument;
      if (key === 's') {
        // Saving never reaches the browser, wherever the focus is.
        event.preventDefault();
        if (asking || now.vehicle === null || now.definition?.read_only) return;
        // A field commits what is typed in it when it loses the focus: that edit is then saved too.
        if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
        void session.save();
        return;
      }
      const target = event.target as HTMLElement;
      if (target.tagName === 'INPUT' || asking || now.definition?.read_only) return;
      const redo = key === 'y' || (key === 'z' && event.shiftKey);
      if (key === 'z' && !event.shiftKey && now.canUndo) {
        event.preventDefault();
        void session.undo();
      } else if (redo && now.canRedo) {
        event.preventDefault();
        void session.redo();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [session, showingResults]);

  const partsWithoutBody = useMemo(
    () => (state.preview === null ? [] : assignPartsToDrawnBodies(state.visualGeometry, state.preview).withoutBody),
    [state.visualGeometry, state.preview],
  );
  const open = useCallback((choice: OpenChoice) => void session.open(choice), [session]);
  const select = useCallback((subject: PropertySubject | null) => void session.select(subject), [session]);
  const selectElement = useCallback((element: ElementReference | null) => void session.select(element === null ? null : { element }), [session]);
  const commit = useCallback((subject: PropertySubject, property: string, value: EditValue, component?: number) => session.setProperty(subject, property, value, component), [session]);
  const create = useCallback(
    (kind: string, name: string, properties: Readonly<Record<string, EditValue>>, attachment: AttachmentSetting | null) => session.createElement(kind, name, properties, attachment),
    [session],
  );
  const showLocation = useCallback(
    (subject: PropertySubject, property: string | null) => {
      void session.select(subject);
      setFocusRequest((previous) => ({ subject, property, serial: (previous?.serial ?? 0) + 1 }));
    },
    [session],
  );
  const refusals = state.check?.report.refusals;
  const checkRefusals = refusals && refusals.length > 0 && (
    <CheckMessageList level="refusals" messages={refusals} tree={state.modelTree ?? []} kinds={state.elementKinds} onShow={showLocation} />
  );
  const showStartPage = state.choosingWhatToOpen || (state.vehicle === null && (state.started || startupProblem !== null));

  const plot = state.plotSubject && <SequencePlotView key={subjectKey(state.plotSubject)} session={session} subject={state.plotSubject} revision={state.revision} />;
  function showResults(directory?: string) {
    setShowingResults(true);
    void resultSession.list(state.vehicleProjectFile?.directory);
    if (directory) void resultSession.open(directory);
  }
  return (
    <div className={['app', showingResults && 'viewing-results', state.definition && 'editing-definition',
      (state.opening || state.changingDocument) && 'opening'].filter(Boolean).join(' ')}>
      <VehicleModelingTopBar
        state={state}
        onShowResults={() => showResults()}
        onReturn={showingResults ? () => setShowingResults(false) : undefined}
        onBackToParent={() => void session.returnFromDefinition()}
        onOpenOwner={() => void session.openOwnerDefinition()}
        jobs={(state.vehicle !== null || state.job !== null) && <JobControls job={state.job} refusal={state.commandRefusal}
          canRun={state.vehicle !== null && !state.choosingWhatToOpen && state.opening === null && !state.changingDocument}
          busy={state.jobActionPending || state.failure !== null}
          onViewResults={showResults}
          onAction={(action) => void session.requestJobAction(action)} />}
        messages={<ServiceMessagesPanel state={state} partsWithoutBody={partsWithoutBody} onShowRefusal={showLocation} />}
        onShowOpenChoices={() => void session.showOpenChoices()}
        onSave={() => void session.save()}
        onSaveAs={() => void session.startSaveAs()}
        onUndo={() => void session.undo()}
        onRedo={() => void session.redo()}
      />
      {/* While a vehicle opens, the panels still show the project it replaces and take no input. */}
      {showingResults && <ResultPage session={resultSession} />}
      <div className="workspace" hidden={showingResults} inert={state.opening !== null || state.changingDocument}>
        <VehicleModelTree
          onAction={(command, args, rowKey) => void session.applyCommand(command, args, rowKey)}
          refusal={state.commandRefusal}
          tree={state.modelTree}
          elementCount={state.outline?.elements.length ?? null}
          kinds={state.elementKinds}
          openedVehicle={state.vehicle}
          selection={state.selection}
          creatingFromRow={state.creation?.rowKey ?? state.attachmentChange?.fromRow?.rowKey ?? null}
          onSelect={select}
          onCreate={(rowKey, offers) => void session.startCreation(rowKey, offers)}
          onAddInstance={() => void session.startAddingInstance()}
          onAttach={(rowKey, bodies) => void session.startAttaching(rowKey, bodies)}
        />
        {!state.definition && <VehicleModelView
          vehicle={state.vehicle}
          visualGeometry={state.visualGeometry}
          preview={state.preview}
          stale={previewIsStale(state)}
          revision={state.revision}
          selection={subjectElement(state.selection)}
          checkRefusals={checkRefusals}
          kinds={state.elementKinds}
          onPick={selectElement}
        >
          {state.sequenceTable && state.selection && 'sequence' in state.selection && !showStartPage && (
            <SequenceEditor key={state.sequenceTable.location.group} table={state.sequenceTable} selected={state.selection.sequence.index}
              session={session} onSelect={select}>{plot}</SequenceEditor>
          )}
          {plot && !state.sequenceTable && !showStartPage && <section className="sequence-editor">{plot}</section>}
          {showStartPage && (
            <VehicleModelingStartPage
              startingPoints={startingPoints}
              vehicleProjects={state.vehicleProjects}
              vehicleProjectsDirectory={state.vehicleProjectsDirectory}
              problem={startupProblem ?? (state.commandRefusal?.source === 'list_vehicle_projects' ? state.commandRefusal.message : null)}
              refusal={state.commandRefusal}
              shownOver={state.vehicle === null ? null : (state.vehicleProjectFile?.name ?? state.outline?.vehicleName ?? '')}
              onOpen={open}
              onLeave={() => session.leaveOpenChoices()}
            />
          )}
        </VehicleModelView>}
        <SelectionPropertyPanel
          state={state}
          focusRequest={focusRequest}
          onCommit={commit}
          onClearOverride={(subject, property, component) => void session.applyCommand('clear_override', { subject, property, component })}
          onClearInvalid={(subject, target) => void session.applyCommand('clear_invalid_override', { subject, ...target })}
          onDismissRefusal={() => session.dismissEditRefusal()}
          onSelect={select}
          onOpenDefinition={(subject) => void session.openDefinition(subject)}
          onChooseCreationOffer={(offer) => void session.chooseCreationOffer(offer)}
          onCreate={create}
          onCancelCreation={() => void session.cancelCreation()}
          onStartChangingAttachment={() => void session.startChangingAttachment()}
          onChooseBodyToAttach={(body) => void session.chooseBodyToAttach(body)}
          onSetAttachment={(setting) => session.setAttachment(setting)}
          onCancelAttachmentChange={() => void session.cancelAttachmentChange()}
          onRequestRemoval={(subject) => void session.requestRemoval(subject)}
          onConfirmRemoval={() => void session.confirmRemoval()}
          onCancelRemoval={() => void session.cancelRemoval()}
        />
      </div>
      {state.definitions && <AddInstanceDialog choices={state.definitions} onAdd={(name, definition) => session.addInstance(name, definition)}
        onCancel={() => session.cancelAddingInstance()} />}
      {state.saveAs !== null && state.vehicleProjectsDirectory !== null && (
        <ProjectSaveAsDialog
          dialog={state.saveAs}
          forDefinition={state.definition !== null}
          vehicleProjectsDirectory={state.definition
            ? `${state.vehicleProjectFile?.directory ?? state.vehicleProjectsDirectory}/definitions` : state.vehicleProjectsDirectory}
          onSave={(name, replacingAnotherProject) => void session.saveAs(name, replacingAnotherProject)}
          onChooseAnotherName={() => session.chooseAnotherName()}
          onCancel={() => session.cancelSaveAs()}
        />
      )}
      {state.confirmLeaveDefinition && state.definition && <LeaveDefinitionDialog
        name={state.definition.name}
        onSave={() => void session.returnFromDefinition('save')}
        onDiscard={() => void session.returnFromDefinition('discard')}
        onKeepEditing={() => session.keepEditingDefinition()} />}
      {state.pendingOpen !== null && (
        <DiscardUnsavedChangesDialog
          edited={editedProjectInSentence(state)}
          chosen={openChoiceInSentence(state.pendingOpen)}
          onDiscard={() => void session.discardChangesAndOpen()}
          onKeepEditing={() => session.keepEditing()}
        />
      )}
    </div>
  );
}
