#pragma once

#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "vehicle_project_sequence_operations.h"

namespace orvd::vehicle_project_editing::internal {

void RegisterSpectrumSequences(SequenceRegistry& registry);
vehicle_project::ProjectSpectrumComponent NewSpectrumComponent(
    vehicle_project::TrackIrregularitySpectrum spectrum);
ModelTreeChoiceAction SelectSpectrumAction();
void AppendSpectrumTables(const vehicle_project::ProjectSpectrum& spectrum,
                          std::vector<ModelTreeNode>& rows);
MechanicalCheckMessage LocateSpectrumMessage(
    const track_irregularity::GenerationParameterLocation& location, std::string reason);

}  // namespace orvd::vehicle_project_editing::internal
