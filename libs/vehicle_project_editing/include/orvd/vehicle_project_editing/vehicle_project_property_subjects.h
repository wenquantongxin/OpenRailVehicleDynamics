#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

#include "orvd/vehicle_project/vehicle_project.h"

// A property can belong to an element, a settings page, an indexed row or a subsystem instance.
// Settings are records of the project that are not
// elements: they are read and edited through properties as an element is, but
// they are never created, removed, renamed or named by a reference, so
// nothing an element alone does reaches them.

namespace orvd::vehicle_project_editing {

// The settings a project holds besides its elements.
enum class ProjectSettings {
    // The magnitude of the gravitational acceleration the vehicle is checked
    // under.
    kGravity,
    // The vehicle definition's vehicle name and mechanical definition
    // identifier, which saving a project as a named project sets.
    kVehicleIdentity,
    kInitialConditions,
    kSimulationSettings,
    // The wheel and the contact computation of the wheel-rail
    // contact record, which a project without the record has none of.
    kWheel,
    kContactComputation,
    kTrackGeometry,
    kTrackCrossSection,
    kIrregularity,
    kSpectrumParameters,
    kAlignment,
    kLevel,
    kGaugeNarrowing,
    kTrackRoll,
};

// Every settings, in the order ProjectSettings declares them.
inline constexpr std::array kProjectSettings{ProjectSettings::kGravity,
                                             ProjectSettings::kVehicleIdentity,
                                             ProjectSettings::kInitialConditions,
                                             ProjectSettings::kSimulationSettings,
                                             ProjectSettings::kWheel,
                                             ProjectSettings::kContactComputation,
                                             ProjectSettings::kTrackGeometry,
                                             ProjectSettings::kTrackCrossSection,
                                             ProjectSettings::kIrregularity,
                                             ProjectSettings::kSpectrumParameters,
                                             ProjectSettings::kAlignment,
                                             ProjectSettings::kLevel,
                                             ProjectSettings::kGaugeNarrowing,
                                             ProjectSettings::kTrackRoll};

// A table in a group, or one of its rows in zero-based declaration order.
struct SequenceSubject {
    std::string group;
    std::string table;
    std::optional<std::size_t> index{};
    bool operator==(const SequenceSubject&) const = default;
};

struct InstanceSubject {
    std::string path;
    bool operator==(const InstanceSubject&) const = default;
};

using PropertySubject =
    std::variant<vehicle_project::ElementReference, ProjectSettings, SequenceSubject, InstanceSubject>;

// The word the modelling service writes the settings as.
[[nodiscard]] std::string_view ProjectSettingsWord(ProjectSettings settings);

// The settings written as `word`, or none when no settings are.
[[nodiscard]] std::optional<ProjectSettings> FindProjectSettingsWrittenAs(std::string_view word);

}  // namespace orvd::vehicle_project_editing
