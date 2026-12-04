import { rowPathOfSubject, rowWithKey } from '../service/find_model_tree_rows.ts';
import { subjectElement, type AttachmentSetting, type CreationOffer, type ElementReference, type InvalidOverride, type RemovableSubject, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import type { SessionState, SetProperty } from '../session/vehicle_editing_session.ts';
import { AttachmentChangeForm } from './AttachmentChangeForm.tsx';
import { ActionRefusal } from './ActionRefusal.tsx';
import { BilingualTitleText } from './BilingualTitleText.tsx';
import { BodyAttachingHead } from './BodyAttachingHead.tsx';
import { BodyAttachmentSummary } from './BodyAttachmentSummary.tsx';
import { BodyToAttachChooser } from './BodyToAttachChooser.tsx';
import { CreationOfferChooser } from './CreationOfferChooser.tsx';
import { DockedPanelTitleStrip } from './DockedPanelTitleStrip.tsx';
import { ElementCreationForm, type CreateElement } from './ElementCreationForm.tsx';
import { ElementCreationHead } from './ElementCreationHead.tsx';
import { ElementRemovalConfirmation } from './ElementRemovalConfirmation.tsx';
import { elementKindTitle } from './find_element_kind_title.ts';
import { SelectedElementHead } from './SelectedElementHead.tsx';
import { SelectedSettingsHead } from './SelectedSettingsHead.tsx';
import { SubjectPropertyList, type PropertyFocusRequest } from './SubjectPropertyList.tsx';

// The property panel. For a selected element: its properties, the control that
// removes it, and the question a removal asks; for an element that is
// attached, how it is attached comes first, and changing it takes the place of
// the properties while it is asked for. For selected settings: their
// properties under the row's title, which are neither removed nor renamed.
// For a row's "+": the choice of a kind when it offers several, then the form
// that creates one; or, for a row that attaches bodies, the choice of the
// body, then how it is to be attached.

export function SelectionPropertyPanel(props: {
  state: SessionState;
  focusRequest: PropertyFocusRequest | null;
  onCommit: SetProperty;
  onDismissRefusal: () => void;
  onSelect: (subject: PropertySubject) => void;
  onOpenDefinition: (subject: PropertySubject) => void;
  onChooseCreationOffer: (offer: CreationOffer) => void;
  onCreate: CreateElement;
  onCancelCreation: () => void;
  onStartChangingAttachment: () => void;
  onChooseBodyToAttach: (body: ElementReference) => void;
  onSetAttachment: (setting: AttachmentSetting) => Promise<boolean>;
  onCancelAttachmentChange: () => void;
  onClearOverride: (subject: PropertySubject, property: string, component?: number) => void;
  onClearInvalid: (subject: PropertySubject, target: InvalidOverride) => void;
  onRequestRemoval: (subject: RemovableSubject) => void;
  onConfirmRemoval: () => void;
  onCancelRemoval: () => void;
}) {
  const { state } = props;
  const { selection, creation, attachmentChange } = state;
  const outline = state.outline?.elements ?? [];
  const elements = outline.filter((element) => !element.name.includes('/'));
  const tree = state.modelTree ?? [];
  const selectedElement = subjectElement(selection);
  const selectElement = (element: ElementReference) => props.onSelect({ element });
  const selectedPath = selection === null ? null : rowPathOfSubject(tree, selection);
  const instance = selection && 'instance' in selection ? selection.instance : null;
  const definitionActions = selection && (instance || selectedElement?.name.includes('/')) && (
    <div className="definition-actions">
      <button type="button" className="chip" onClick={() => props.onOpenDefinition(selection)}>
        Open definition <span className="zh">打开定义</span>
      </button>
      <ActionRefusal refusal={state.commandRefusal} source="open_definition" />
    </div>
  );
  const attachmentOf = (kind: string) => state.elementKinds.find((each) => each.kind === kind)?.attachment ?? null;
  const properties =
    selection === null ? null : (
      <SubjectPropertyList
        selection={selection}
        properties={state.properties}
        invalidOverrides={state.invalidOverrides}
        onClearInvalid={(target) => props.onClearInvalid(selection, target)}
        onClearOverride={props.onClearOverride}
        elements={outline}
        kinds={state.elementKinds}
        editRefusal={state.editRefusal}
        checkRefusals={state.check?.report.refusals ?? []}
        renaming={state.renaming}
        focusRequest={props.focusRequest}
        onCommit={props.onCommit}
        onDismissRefusal={props.onDismissRefusal}
      />
    );
  const changeForm = (description: NonNullable<ReturnType<typeof attachmentOf>>, offersFree: boolean) =>
    attachmentChange?.body != null && (
      <AttachmentChangeForm
        key={attachmentChange.body.element.name}
        description={description}
        kinds={state.elementKinds}
        body={attachmentChange.body}
        offersFree={offersFree}
        elements={elements}
        refusal={attachmentChange.refusal}
        onSelectElement={selectElement}
        onApply={props.onSetAttachment}
        onCancel={props.onCancelAttachmentChange}
      />
    );

  const removal = state.pendingRemoval && <ElementRemovalConfirmation removal={state.pendingRemoval} kinds={state.elementKinds} onConfirm={props.onConfirmRemoval} onCancel={props.onCancelRemoval} />;
  const head = (subject: RemovableSubject, name: string, kindTitle: { en: string; zh: string }) =>
    <SelectedElementHead name={name} kindTitle={kindTitle} removalPending={removal !== null}
      refusal={state.commandRefusal?.source === 'get_removal_consequences' || state.commandRefusal?.source === 'remove_element' ? state.commandRefusal : null}
      onRemove={state.canRemove ? () => props.onRequestRemoval(subject) : null} />;
  let shown;
  if (creation !== null) {
    const fromRow = rowWithKey(tree, creation.rowKey);
    const chosen = creation.chosen;
    shown = (
      <>
        <ElementCreationHead fromRow={fromRow} kindTitle={chosen === null ? null : elementKindTitle(state.elementKinds, chosen.kind)} />
        {chosen === null ? (
          <CreationOfferChooser kinds={state.elementKinds} offers={creation.offers} onChoose={props.onChooseCreationOffer} onCancel={props.onCancelCreation} />
        ) : (
          <ElementCreationForm
            key={`${creation.rowKey}/${chosen.kind}`}
            kind={state.elementKinds.find((kind) => kind.kind === chosen.kind)!}
            fixedProperties={chosen.fixedProperties}
            elements={outline}
            kinds={state.elementKinds}
            onCreate={props.onCreate}
            onCancel={props.onCancelCreation}
          />
        )}
      </>
    );
  } else if (attachmentChange !== null && attachmentChange.fromRow !== null) {
    const fromRow = attachmentChange.fromRow;
    const description = attachmentOf(attachmentChange.body?.element.kind ?? fromRow.bodies[0]!.kind)!;
    shown = (
      <>
        <BodyAttachingHead description={description} fromRow={rowWithKey(tree, fromRow.rowKey)} body={attachmentChange.body?.element ?? null} />
        {attachmentChange.body === null ? (
          <BodyToAttachChooser bodies={fromRow.bodies} onChoose={props.onChooseBodyToAttach} onCancel={props.onCancelAttachmentChange} />
        ) : (
          changeForm(description, false)
        )}
      </>
    );
  } else if (selection === null) {
    shown = state.vehicle !== null && (
      <p className="panel-empty">
        {state.definition ? <>Select a tree item. <span className="zh">选择模型树条目。</span></> :
          <>Select a tree item or a 3D object. <span className="zh">选择模型树条目或三维对象。</span></>}
      </p>
    );
  } else if (selectedElement !== null) {
    const kind = state.elementKinds.find((each) => each.kind === selectedElement.kind);
    const description = kind?.attachment ?? null;
    const link = kind?.link;
    let below;
    if (removal) {
      below = removal;
    } else if (description !== null && attachmentChange?.body != null) {
      below = changeForm(description, true);
    } else {
      below = (
        <>
          {description !== null && state.attachment !== null && (
            <BodyAttachmentSummary
              description={description}
              attachment={state.attachment}
              kinds={state.elementKinds}
              onSelectElement={selectElement}
              onChange={props.onStartChangingAttachment}
            />
          )}
          {link && rowPathOfSubject(tree, link.subject) && (
            <button type="button" className="property-link" onClick={() => props.onSelect(link.subject)}>
              <BilingualTitleText title={link.title} />
            </button>
          )}
          {properties}
        </>
      );
    }
    shown = (
      <>
        {head({ element: selectedElement }, selectedElement.name, elementKindTitle(state.elementKinds, selectedElement.kind))}
        {definitionActions}
        {below}
      </>
    );
  } else if ('instance' in selection) {
    shown = <>{head(selection, selection.instance, selectedPath!.at(-2)!.title!)}
      {state.selectionNote && <p className="form-note" role="status"><BilingualTitleText title={state.selectionNote} /></p>}
      {definitionActions}{removal ?? properties}</>;
  } else {
    const row = selectedPath?.at(-1);
    shown = (
      <>
        {row?.title != null && <SelectedSettingsHead title={row.title} within={selectedPath !== null && selectedPath.length > 1 ? selectedPath[0]!.title : null} />}
        {properties}
      </>
    );
  }

  return (
    <aside className="panel properties-panel">
      <DockedPanelTitleStrip en="Properties" zh="属性" detail={selection === null || attachmentChange?.fromRow != null ? undefined : `${state.properties.length}`} />
      {shown}
    </aside>
  );
}
