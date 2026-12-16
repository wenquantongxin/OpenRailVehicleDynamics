#pragma once

// A project document has two keys, model and run. Only the root supplies run settings.
// A pure definition has a null run. Referencing a saved project reads only its model.
//
// In model, vehicle_definition gives the local mechanics and visual_definition the shapes.
// Either may be inline or a file reference. visual_definition may also be null.
// wheel_rail_contact_declaration lists carriers and interfaces. initial_state gives local defaults
// with reference_frame set to "world" or "track". Each may be inline, a typed import or null.
// element_groups is an array of display groups. subsystems is an ordered array of instances.
// A saved instance contains name and model. Source manifests may instead declare a
// definition file and initial_values, applied once when importing the model.
//
// {"file": "..."} is relative to the declaring file, {"data_file": "..."} to the data root.
// from_contact_record takes a file reference and imports local declarations or root wheel
// and computation parameters. from_resolved_startup imports local track-frame initial values
// or the root rail-profile vertical datum, according to where the reference appears.
// An edited local declaration or initial state in a pure manifest keeps its typed source
// for wheel and rail defaults and stores its model data in value alongside that reference.
// A saved project stores the resolved wheel profile, including its original point arrays,
// in run.wheel_rail_contact.parameters.wheel.profile.
//
// Object addresses use '/' between segments. Element and instance names exclude '/'.
// Force endpoints start at the definition owning the force. Each target in initial_values
// starts at the referenced definition. Inner instances override definition defaults, then
// outer instances override those values. Position and velocity overrides replace individual
// components. A quaternion replaces the whole rotation, and the list of components kept by a
// preload calculation the whole list: an empty one keeps none. Records leave that list out when
// they keep none. Physically incomplete drafts round-trip.

#include <array>

#include "orvd/vehicle_project/vehicle_project.h"
#include "strict_json.h"

namespace orvd::vehicle_project::internal {

[[nodiscard]] SubsystemDefinition DecodeSubsystemDefinition(
    const configuration::strict_json::Json& model,
    const configuration::ResolvedStartupState* startup, const std::filesystem::path& mechanical_file);
[[nodiscard]] configuration::strict_json::Json EncodeSubsystemDefinition(
    const SubsystemDefinition& model);

[[nodiscard]] ProjectContactSettings DecodeProjectContactSettings(const configuration::strict_json::Json& value);
[[nodiscard]] ProjectRunSettings DecodeProjectRunSettings(
    const configuration::strict_json::Json& run);
[[nodiscard]] configuration::strict_json::Json EncodeProjectRunSettings(
    const ProjectRunSettings& run);

inline constexpr std::array kAxisNames{"x", "y", "z"};
// A set of axes is an array of their names.
[[nodiscard]] std::array<bool, 3> DecodeAxes(const configuration::strict_json::Json& value,
                                             const std::string& path);

void ApplyManifestInitialValues(SubsystemDefinition& model,
                                const configuration::strict_json::Json& values,
                                const std::string& address, const std::string& path);
void ValidateSubsystemNames(const configuration::strict_json::Json& model, const std::string& path);

}  // namespace orvd::vehicle_project::internal
