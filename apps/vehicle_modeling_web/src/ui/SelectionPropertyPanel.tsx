import { rowPathOfSubject, rowWithKey } from '../service/find_model_tree_rows.ts';
import { subjectElement, type AttachmentSetting, type CreationOffer, type ElementReference, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
import type { SessionState, SetProperty } from '../session/vehicle_editing_session.ts';
import { AttachmentChangeForm } from './AttachmentChangeForm.tsx';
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
import { WrappableElementName } from './WrappableElementName.tsx';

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
  onChooseCreationOffer: (offer: CreationOffer) => void;
  onCreate: CreateElement;
  onCancelCreation: () => void;
  onStartChangingAttachment: () => void;
  onChooseBodyToAttach: (body: ElementReference) => void;
  onSetAttachment: (setting: AttachmentSetting) => Promise<boolean>;
  onCancelAttachmentChange: () => void;
  onRequestRemoval: (element: ElementReference) => void;
  onConfirmRemoval: () => void;
  onCancelRemoval: () => void;
}) {
  const { state } = props;
  const { selection, creation, attachmentChange } = state;
  const elements = state.outline?.elements.filter((element) => !element.name.includes('/')) ?? [];
  const tree = state.modelTree ?? [];
  const selectedElement = subjectElement(selection);
  const selectElement = (element: ElementReference) => props.onSelect({ element });
  const selectedPath = selection === null ? null : rowPathOfSubject(tree, selection);
  const attachmentOf = (kind: string) => state.elementKinds.find((each) => each.kind === kind)?.attachment ?? null;
  const properties =
    selection === null ? null : (
      <SubjectPropertyList
        selection={selection}
        properties={state.properties}
        elements={elements}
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
            elements={elements}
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
        Select a tree item or a 3D object. <span className="zh">选择模型树条目或三维对象。</span>
      </p>
    );
  } else if (selectedElement !== null) {
    const kind = state.elementKinds.find((each) => each.kind === selectedElement.kind);
    const description = kind?.attachment ?? null;
    const link = kind?.link;
    let below;
    if (state.pendingRemoval !== null) {
      below = <ElementRemovalConfirmation removal={state.pendingRemoval} kinds={state.elementKinds} onConfirm={props.onConfirmRemoval} onCancel={props.onCancelRemoval} />;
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
          {link && (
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
        <SelectedElementHead
          selection={selectedElement}
          kindTitle={elementKindTitle(state.elementKinds, selectedElement.kind)}
          removalPending={state.pendingRemoval !== null}
          refusal={state.commandRefusal?.source === 'get_removal_consequences' || state.commandRefusal?.source === 'remove_element' ? state.commandRefusal : null}
          onRemove={state.properties.some((reading) => reading.editable) ? () => props.onRequestRemoval(selectedElement) : null}
        />
        {below}
      </>
    );
  } else if ('instance' in selection) {
    const group = selectedPath?.at(-2)?.title;
    shown = (
      <>
        <div className="selection-head">
          <div className="selection-title">
            {group && <span className="selection-kind"><BilingualTitleText title={group} /></span>}
            <span className="selection-name"><WrappableElementName name={selection.instance} /></span>
          </div>
        </div>
        {properties}
      </>
    );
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
