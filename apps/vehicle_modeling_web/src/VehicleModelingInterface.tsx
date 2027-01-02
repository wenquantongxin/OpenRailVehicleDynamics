import { lazy, Suspense, useCallback, useEffect, useMemo, useRef, useState, useSyncExternalStore } from 'react';

import { assignPartsToDrawnBodies } from './scene/vehicle_preview_scene.ts';
import { fetchProjectStartingPoints, type ProjectStartingPoint } from './service/fetch_project_starting_points.ts';
import { fetchVehicleProjectsDirectory } from './service/fetch_vehicle_projects_directory.ts';
import { modelingServerCommandChannel } from './service/modeling_server_command_channel.ts';
import { subjectElement, subjectKey, type AttachmentSetting, type ElementReference, type PropertySubject } from './service/vehicle_modeling_service_protocol.ts';
import { readStartLinkFromPageAddress } from './session/read_start_link_from_page_address.ts';
import { ResultCurvesSession } from './session/result_curves_session.ts';
import { previewIsStale, VehicleEditingSession, type EditValue, type OpenChoice, type OpenedVehicle, type StartLink } from './session/vehicle_editing_session.ts';
import { CheckMessageList } from './ui/CheckMessageList.tsx';
import { titleText } from './ui/BilingualTitleText.tsx';
import { DiscardUnsavedChangesDialog } from './ui/DiscardUnsavedChangesDialog.tsx';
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
import { VehicleModelView, type SetModelView } from './ui/VehicleModelView.tsx';

// The modelling interface: top bar, component tree, 3D view, property panel
// and message area around one editing session, which starts from what the
// service has open; the page's link (read_start_link_from_page_address.ts) is
// followed only when nothing is. A link is handled once: the page's address
// drops it, so that a reload resumes the session without it.

const serverOrigin = window.location.origin;
const ModelingChatPanel = lazy(() => import('./ui/ModelingChatPanel.tsx'));
const PageChat = lazy(() => import('./ui/PageChat.tsx'));

export function VehicleModelingInterface({ pageOnly = false }: { pageOnly?: boolean }) {
  const send = useMemo(() => modelingServerCommandChannel(serverOrigin), []);
  const session = useMemo(() => new VehicleEditingSession(send), [send]);
  const resultSession = useMemo(() => new ResultCurvesSession(send), [send]);
  const [showingResults, setShowingResults] = useState(false);
  const resultPage = useSyncExternalStore(resultSession.subscribe, () =>
    resultSession.state.directory ? 'results' : resultSession.state.results.length ? 'chooseRun' : 'noRuns');
  const [assistantOpen, setAssistantOpen] = useState(false);
  const state = useSyncExternalStore(session.subscribe, () => session.state);
  const [startingPoints, setStartingPoints] = useState<ProjectStartingPoint[] | null>(null);
  const examples = (startingPoints ?? []).flatMap(({ exampleFile, title }) =>
    exampleFile === undefined ? [] : [{ name: titleText(title), file: exampleFile }]);
  const [startupProblem, setStartupProblem] = useState<string | null>(null);
  const [focusRequest, setFocusRequest] = useState<PropertyFocusRequest | null>(null);
  const [expandedFor, setExpandedFor] = useState<OpenedVehicle | null>(null);
  const viewControls = useRef<SetModelView>(null);
  const [chat, setChat] = useState<{ vehicle: OpenedVehicle; active: boolean } | null>(null);
  const currentChat = chat?.vehicle === state.vehicle ? chat : null;
  const showProperties = useCallback(() => setChat(previous => previous && { ...previous, active: false }), []);
  const propertiesExpanded = state.modelOnly || (state.vehicle !== null && expandedFor === state.vehicle);
  const showInProperties = useCallback((action: () => void) => {
    showProperties();
    setExpandedFor(session.state.vehicle);
    action();
  }, [session, showProperties]);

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
      if (!superseded && session.state.selection !== null) setExpandedFor(session.state.vehicle);
      if (window.location.search !== '') window.history.replaceState(null, '', window.location.pathname + (pageOnly ? '?agent=ui' : ''));
    };
    start().catch((error: unknown) => {
      if (!superseded) setStartupProblem(error instanceof Error ? error.message : String(error));
    });
    return () => {
      superseded = true;
    };
  }, [session, pageOnly]);

  useEffect(() => {
    if (state.job?.status !== 'running' || state.jobActionPending || state.failure !== null) return;
    const timer = window.setTimeout(() => void session.refreshRunningJob(), 1000);
    return () => window.clearTimeout(timer);
  }, [session, state.job, state.jobActionPending, state.failure]);

  useEffect(() => {
    const onKey = (event: KeyboardEvent): void => {
      if (!(event.ctrlKey || event.metaKey) || event.altKey) return;
      const key = event.key.toLowerCase();
      if (event.target instanceof Element && event.target.closest('.page-chat')) {
        if (key === 's') event.preventDefault();
        return;
      }
      if (showingResults || event.target instanceof HTMLTextAreaElement) return;
      const now = session.state;
      const asking = now.saveAs !== null || now.pendingOpen !== null || now.definitions !== null;
      if (key === 's') {
        // Saving never reaches the browser, wherever the focus is.
        event.preventDefault();
        if (asking || now.vehicle === null) return;
        // A field commits what is typed in it when it loses the focus: that edit is then saved too.
        if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
        void session.save();
        return;
      }
      const target = event.target as HTMLElement;
      if (target.tagName === 'INPUT' || asking) return;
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
  const select = useCallback((subject: PropertySubject | null) => {
    if (subject !== null) setExpandedFor(session.state.vehicle);
    void session.select(subject);
  }, [session]);
  const selectElement = useCallback((element: ElementReference | null) => select(element === null ? null : { element }), [select]);
  const commit = useCallback((subject: PropertySubject, property: string, value: EditValue) => session.setProperty(subject, property, value), [session]);
  const create = useCallback(
    (kind: string, name: string, properties: Readonly<Record<string, EditValue>>, attachment: AttachmentSetting | null) => session.createElement(kind, name, properties, attachment),
    [session],
  );
  const cancelForm = () => void session.cancelForm();
  const showLocation = useCallback(
    (subject: PropertySubject, property: string | null) => {
      showInProperties(() => session.select(subject, 'check'));
      setFocusRequest((previous) => ({ subject, property, serial: (previous?.serial ?? 0) + 1 }));
    },
    [session, showInProperties],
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
  const localDialog = pageOnly && (state.definitions !== null || state.saveAs !== null || state.pendingOpen !== null);
  const editor = (
    <div className="editor-content" inert={localDialog}>
      <VehicleModelingTopBar
        state={state}
        onShowResults={() => showResults()}
        onReturn={showingResults ? () => setShowingResults(false) : undefined}
        jobs={((!state.modelOnly && state.vehicle !== null) || state.job !== null) && <JobControls job={state.job} refusal={state.commandRefusal}
          canRun={state.vehicle !== null && !state.choosingWhatToOpen && state.opening === null && !state.modelOnly}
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
      <div className="workspace" hidden={showingResults} inert={state.opening !== null}>
        {pageOnly && showStartPage && state.vehicle === null ? (
          <aside className="panel tree-panel start-guide">
            <h2>第一次使用 ORVD？</h2>
            <p>可以直接描述你想建的模型，也可以从右侧选择一个起点。</p>
            <section>
              <strong>用一句话建模</strong>
              <p>“帮我搭一个单摆，仿真 5 秒，播放它的运动。”</p>
              {!assistantOpen && <button type="button" onClick={() => setAssistantOpen(true)}>打开 AI 建模助手</button>}
            </section>
            <strong>自己动手</strong>
            <p>点击“新建工程”下的卡片直接开始。已有工程可在“我的工程”中打开。</p>
          </aside>
        ) : <VehicleModelTree
          tree={state.modelTree}
          elementCount={state.outline?.elements.length ?? null}
          kinds={state.elementKinds}
          openedVehicle={state.vehicle}
          selection={state.selection}
          creatingFromRow={state.creation?.row.key ?? state.attachmentChange?.fromRow?.rowKey ?? null}
          onSelect={select}
          onCreate={(row) => showInProperties(() => session.startCreation(row))}
          onAddInstance={(owner) => showInProperties(() => session.startAddingInstance(owner))}
          onAttach={(rowKey, bodies) => showInProperties(() => session.startAttaching(rowKey, bodies))}
        />}
        {(!state.modelOnly || showStartPage) && <VehicleModelView
          controls={viewControls}
          vehicle={state.vehicle}
          visualGeometry={state.visualGeometry}
          preview={state.preview}
          stale={previewIsStale(state)}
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
              visible={!showingResults}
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
        {state.vehicle !== null && <SelectionPropertyPanel
          state={state}
          expanded={propertiesExpanded}
          chatActive={currentChat?.active ?? false}
          onShowProperties={showProperties}
          onShowChat={pageOnly ? undefined : () => {
            if (state.vehicle) setChat({ vehicle: state.vehicle, active: true });
          }}
          chat={currentChat && <Suspense fallback={<p className="panel-empty">正在载入对话…</p>}>
            <ModelingChatPanel session={session} state={state} view={viewControls} results={resultSession} showResults={() => showResults()}
              visible={currentChat.active && propertiesExpanded && !showingResults} onLocate={showLocation} />
          </Suspense>}
          onToggle={() => setExpandedFor(propertiesExpanded ? null : state.vehicle)}
          onAction={(command, args) => session.applyCommand(command, args)}
          focusRequest={focusRequest}
          onCommit={commit}
          onDismissRefusal={() => session.dismissEditRefusal()}
          onSelect={select}
          onChooseCreationOffer={(offer) => void session.chooseCreationOffer(offer)}
          onCreate={create}
          onCancelForm={cancelForm}
          onStartChangingAttachment={() => void session.startChangingAttachment()}
          onChooseBodyToAttach={(body) => void session.chooseBodyToAttach(body)}
          onSetAttachment={(setting) => session.setAttachment(setting)}
          onRequestRemoval={(subject) => void session.requestRemoval(subject)}
          onConfirmRemoval={() => void session.confirmRemoval()}
          onCancelRemoval={() => void session.cancelRemoval()}
        />}
      </div>
    </div>
  );

  const workspace = (
    <div className={['app', state.vehicle !== null && 'with-properties', !propertiesExpanded && 'properties-collapsed', showingResults && 'viewing-results',
      state.modelOnly && !state.choosingWhatToOpen && 'model-only', state.opening && 'opening'].filter(Boolean).join(' ')}>
      {/* The front dialog precedes the project chooser in the page's reading order. */}
      <div className={localDialog ? 'workspace-shade' : 'workspace-dialogs'}>
        {state.definitions && <AddInstanceDialog choices={state.definitions} examples={examples} onAdd={(name, definition) => session.addInstance(name, definition)}
          onCancel={cancelForm} />}
        {state.saveAs !== null && state.vehicleProjectsDirectory !== null && (
          <ProjectSaveAsDialog
            dialog={state.saveAs}
            vehicleProjectsDirectory={state.vehicleProjectsDirectory}
            onSave={(name, replacingAnotherProject) => void session.saveAs(name, replacingAnotherProject)}
            onChooseAnotherName={() => session.chooseAnotherName()}
            onCancel={() => session.cancelSaveAs()}
          />
        )}
        {state.pendingOpen !== null && (
          <DiscardUnsavedChangesDialog
            edited={editedProjectInSentence(state)}
            chosen={openChoiceInSentence(state.pendingOpen)}
            onDiscard={() => void session.discardChangesAndOpen()}
            onKeepEditing={() => session.keepEditing()}
          />
        )}
      </div>
      {editor}
    </div>
  );
  // Keep chat outside the controls it operates. Only the visible page selects the starter examples.
  return <>{workspace}{pageOnly && <Suspense>
    <PageChat collapsed={!assistantOpen} onToggle={() => setAssistantOpen(open => !open)}
      page={localDialog ? 'dialog' : showingResults ? resultPage : showStartPage ? 'start' : state.modelOnly ? 'definition' : 'model'} />
  </Suspense>}</>;
}
