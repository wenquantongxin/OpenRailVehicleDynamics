import type { ReactNode } from 'react';
import { rowPathOfSubject, rowWithKey } from '../service/find_model_tree_rows.ts';
import { subjectElement, type AttachmentSetting, type CreationOffer, type ElementReference, type RemovableSubject, type PropertySubject } from '../service/vehicle_modeling_service_protocol.ts';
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
import { PropertyHeading } from './PropertyHeading.tsx';
import { SelectedElementHead } from './SelectedElementHead.tsx';
import { SelectedSettingsHead } from './SelectedSettingsHead.tsx';
import { SettingsActions, type ApplySettingsAction } from './SettingsActions.tsx';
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
  expanded: boolean;
  chat: ReactNode;
  chatActive: boolean;
  onShowProperties: () => void;
  onShowChat?: () => void;
  onToggle: () => void;
  onAction: ApplySettingsAction;
  focusRequest: PropertyFocusRequest | null;
  onCommit: SetProperty;
  onDismissRefusal: () => void;
  onSelect: (subject: PropertySubject) => void;
  onChooseCreationOffer: (offer: CreationOffer) => void;
  onCreate: CreateElement;
  onCancelForm: () => void;
  onStartChangingAttachment: () => void;
  onChooseBodyToAttach: (body: ElementReference) => void;
  onSetAttachment: (setting: AttachmentSetting) => Promise<boolean>;
  onRequestRemoval: (subject: RemovableSubject) => void;
  onConfirmRemoval: () => void;
  onCancelRemoval: () => void;
}) {
  const { state } = props;
  const { selection, creation, attachmentChange } = state;
  const tree = state.modelTree ?? [];
  const selectedElement = subjectElement(selection);
  const builtinTitle = selectedElement?.builtin ? selectedElement.title : undefined;
  const selectElement = (element: ElementReference) => props.onSelect({ element });
  const selectedPath = selection === null ? null : rowPathOfSubject(tree, selection);
  const attachmentOf = (kind: string) => state.elementKinds.find((each) => each.kind === kind)?.attachment ?? null;
  const propertyList =
    selection === null ? null : (
      <SubjectPropertyList
        selection={selection}
        properties={state.properties}
        kinds={state.elementKinds}
        editRefusal={state.editRefusal}
        checkRefusals={state.check?.report.refusals ?? []}
        renaming={state.renaming}
        focusRequest={props.focusRequest}
        onCommit={props.onCommit}
        onDismissRefusal={props.onDismissRefusal}
      />
    );
  const row = selectedPath?.at(-1);
  const properties = row && row.actions.length > 0 ? <div className="settings-content">
    {propertyList}
    <SettingsActions key={row.key} actions={row.actions} revision={state.revision} refusal={state.commandRefusal}
      onApply={(command, args) => props.onAction(command, selectedElement ? { ...args, element_name: selectedElement.name } : args)} />
  </div> : propertyList;
  const removal = state.pendingRemoval && <ElementRemovalConfirmation removal={state.pendingRemoval} kinds={state.elementKinds} onConfirm={props.onConfirmRemoval} onCancel={props.onCancelRemoval} />;
  const head = (subject: RemovableSubject, name: string, kindTitle: { en: string; zh: string }) =>
    <>
      <SelectedElementHead name={name} kindTitle={kindTitle} removalPending={removal !== null}
        refusal={state.commandRefusal?.source === 'get_removal_consequences'
          || state.commandRefusal?.source === 'remove_element' ? state.commandRefusal : null}
        onRemove={state.canRemove ? () => props.onRequestRemoval(subject) : null} />
      {state.selectionNote && (
        <p className="form-note" role="status">
          <BilingualTitleText title={state.selectionNote} />
        </p>
      )}
    </>;
  let shown;
  if (creation !== null) {
    const { row, kinds, chosen } = creation;
    shown = (
      <>
        <ElementCreationHead fromRow={row} kindTitle={chosen === null ? null : elementKindTitle(kinds, chosen.kind)} />
        {chosen === null ? (
          <CreationOfferChooser kinds={kinds} offers={row.creates} onChoose={props.onChooseCreationOffer} onCancel={props.onCancelForm} />
        ) : (
          <ElementCreationForm
            key={creation.id}
            kind={kinds.find((kind) => kind.kind === chosen.kind)!}
            fixedProperties={chosen.fixedProperties}
            kinds={kinds}
            onCreate={props.onCreate}
            onCancel={props.onCancelForm}
          />
        )}
      </>
    );
  } else if (attachmentChange !== null) {
    const { body, fromRow, refusal } = attachmentChange;
    const description = attachmentOf(body === null ? fromRow.bodies[0]!.kind : body.element.kind)!;
    shown = (
      <>
        <BodyAttachingHead description={description} fromRow={fromRow && rowWithKey(tree, fromRow.rowKey)} body={body?.element ?? null} />
        {body === null ? (
          <BodyToAttachChooser bodies={fromRow.bodies} onChoose={props.onChooseBodyToAttach} onCancel={props.onCancelForm} />
        ) : (
          <AttachmentChangeForm key={body.element.name} description={description} kinds={state.elementKinds}
            body={body} offersFree={fromRow === null} refusal={refusal}
            onSelectElement={selectElement} onApply={props.onSetAttachment} onCancel={props.onCancelForm} />
        )}
      </>
    );
  } else if (selection === null) {
    shown = <p className="panel-empty">Select a tree item. <span className="zh">选择模型树条目。</span></p>;
  } else if (builtinTitle) {
    shown = <div className="selection-head"><PropertyHeading title={builtinTitle} readOnly /></div>;
  } else if (selectedElement !== null) {
    const kind = state.elementKinds.find((each) => each.kind === selectedElement.kind);
    const description = kind?.attachment ?? null;
    const link = kind?.link;
    let below;
    if (removal) {
      below = removal;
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
        {below}
      </>
    );
  } else if ('instance' in selection) {
    shown = <>{head(selection, selection.instance, selectedPath!.at(-2)!.title!)}
      {removal ?? properties}</>;
  } else {
    shown = (
      <>
        {row?.title != null && <SelectedSettingsHead title={row.title} within={selectedPath !== null && selectedPath.length > 1 ? selectedPath[0]!.title : null} />}
        {properties}
      </>
    );
  }

  const count = selection !== null && !builtinTitle && !creation && !attachmentChange ? String(state.properties.length) : undefined;
  const toggleLabel = props.expanded ? 'Collapse properties 收起属性' : 'Expand properties 展开属性';
  return (
    <aside className="panel properties-panel">
      {state.modelOnly ? <DockedPanelTitleStrip en="Properties" zh="属性" detail={count} /> : props.expanded ? (
        <div className="panel-head workspace-tabs">
          <button type="button" aria-label="Properties 属性" aria-pressed={!props.chatActive} onClick={props.onShowProperties}>
            Properties <span className="zh">属性</span> {count && <span className="detail">{count}</span>}
          </button>
          {props.onShowChat && <button type="button" aria-pressed={props.chatActive} onClick={props.onShowChat}
            disabled={!!(creation || attachmentChange || removal)}>
            Chat <span className="zh">对话</span>
          </button>}
          <button type="button" className="properties-toggle" aria-expanded="true" aria-label={toggleLabel} title={toggleLabel}
            onClick={props.onToggle}><span className="chevron" aria-hidden="true" /></button>
        </div>
      ) : (
        <button type="button" className="panel-head properties-toggle" aria-expanded={props.expanded}
          aria-controls="properties-content" aria-label={toggleLabel} title={toggleLabel} onClick={props.onToggle}>
          <span className="properties-title"><BilingualTitleText title={props.chatActive ? { en: 'Chat', zh: '对话' } : { en: 'Properties', zh: '属性' }} /></span>
          <span className="chevron" aria-hidden="true" />
        </button>
      )}
      <div id="properties-content" className="properties-content" hidden={!props.expanded || props.chatActive}>{shown}</div>
      {props.chat && <div className="properties-content" hidden={!props.expanded || !props.chatActive}>{props.chat}</div>}
    </aside>
  );
}
