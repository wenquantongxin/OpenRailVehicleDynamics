#include <stdexcept>

#include "vehicle_project_sequence_operations.h"
#include "vehicle_project_spectrum_editing.h"
#include "vehicle_project_track_profile_operations.h"

namespace orvd::vehicle_project_editing {

const internal::SequenceOperations& internal::OperationsFor(const SequenceSubject& subject) {
    static const auto groups = [] {
        SequenceRegistry registry;
        RegisterTrackProfileSequences(registry);
        RegisterSpectrumSequences(registry);
        return registry;
    }();
    const auto group = groups.find(subject.group);
    if (group == groups.end())
        throw std::invalid_argument("unknown sequence '" + subject.group + "/" + subject.table +
                                    "'");
    return *group->second;
}

SequenceTable ReadSequenceTable(const vehicle_project::VehicleProject& project,
                                const SequenceSubject& subject) {
    return internal::OperationsFor(subject).table(project, subject);
}

std::expected<PropertySubject, SubjectEditRefusal> internal::AssignSequenceRowProperty(
    vehicle_project::VehicleProject& project, const SequenceSubject& row, std::string_view name,
    const PropertyValue& value) {
    try {
        OperationsFor(row).assign(project, row, name, value);
        return row;
    } catch (const std::invalid_argument& e) {
        return std::unexpected(SubjectEditRefusal{row, std::string(name), e.what()});
    }
}

std::expected<SequenceSubject, SubjectEditRefusal> internal::EditSequenceRows(
    vehicle_project::VehicleProject& project, const SequenceSubject& table, std::size_t index,
    const SequenceEdit& edit) {
    try {
        return OperationsFor(table).edit(project, table, index, edit);
    } catch (const std::invalid_argument& e) {
        return std::unexpected(SubjectEditRefusal{table, std::nullopt, e.what()});
    }
}

}  // namespace orvd::vehicle_project_editing
