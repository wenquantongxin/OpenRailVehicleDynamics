#pragma once

#include <map>

#include "orvd/vehicle_project_editing/vehicle_project_sequences.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"

namespace orvd::vehicle_project_editing::internal {

struct SequenceOperations {
    SequenceTable (*table)(const vehicle_project::VehicleProject&, const SequenceSubject&);
    std::vector<PropertyReading> (*read)(const vehicle_project::VehicleProject&,
                                         const SequenceSubject&);
    std::expected<const PropertyDescription*, std::string> (*describe)(const SequenceSubject&,
                                                                       std::string_view);
    void (*assign)(vehicle_project::VehicleProject&, const SequenceSubject&, std::string_view,
                   const PropertyValue&);
    SequenceSubject (*edit)(vehicle_project::VehicleProject&, const SequenceSubject&, std::size_t,
                            const SequenceEdit&);
    bool has_plot;
};
using SequenceRegistry = std::map<std::string_view, const SequenceOperations*>;

[[nodiscard]] const SequenceOperations& OperationsFor(const SequenceSubject& subject);
[[nodiscard]] std::expected<PropertySubject, SubjectEditRefusal> AssignSequenceRowProperty(
    vehicle_project::VehicleProject& project, const SequenceSubject& subject, std::string_view name,
    const PropertyValue& value);
[[nodiscard]] std::expected<SequenceSubject, SubjectEditRefusal> EditSequenceRows(
    vehicle_project::VehicleProject& project, const SequenceSubject& table, std::size_t index,
    const SequenceEdit& edit);

}  // namespace orvd::vehicle_project_editing::internal
