#pragma once

#include <filesystem>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"

namespace orvd::vehicle_project {

struct SubsystemContactDefaults {
    struct Parameters {
        configuration::VehicleWheelContactConfiguration wheel;
        configuration::VehicleContactComputationSettings computation;
    };
    std::string instance_path;
    std::optional<Parameters> parameters;
    std::optional<RailProfileVerticalDatum> rail_datum;
    std::string load_condition_identifier;
};

// Read embedded instance models or import them from a source manifest. A file
// reference is relative to its declaring document, a data_file to the data root.
// An imported document contributes only its model.
// Wheel profile paths in records under examples_root resolve against that root. Supply
// defaults when starting a runnable project from the root model of a source manifest.
// The file format is described in src/vehicle_project_json_reading_and_writing.h.
[[nodiscard]] ProjectDocument ReadProjectDocument(
    const std::filesystem::path& path, const std::filesystem::path& data_root,
    const std::filesystem::path& examples_root = {},
    std::vector<SubsystemContactDefaults>* defaults = nullptr);
void WriteProjectDocument(const ProjectDocument& document, const std::filesystem::path& path);

// Import an independent model under the given owner. Pass an absolute file or a data-root reference.
// When composing a runnable root, also read the incoming definition's wheel-rail defaults.
std::vector<SubsystemContactDefaults> AppendSubsystemFromFile(
    VehicleProject& project, std::string name, ProjectFileReference definition,
    const std::filesystem::path& data_root,
    bool read_contact_defaults = false, const std::string& owner = {},
    const std::filesystem::path& examples_root = {});

// Change the instance and its declaring source row together when editing a manifest.
void RenameSubsystemInstance(VehicleProject& project, const std::string& name,
                             const std::string& replacement);
void EraseSubsystemInstance(VehicleProject& project, const std::string& name);

// Reapply the manifest's declared values after a caller supplies its own startup conditions.
void ApplyDeclaredInstanceInitialValues(const ProjectDocument& manifest, SubsystemInstance& instance);

// A saved project owns its instance models. A save writes a pending file next to the
// destination, closes it, then renames it into place.
[[nodiscard]] VehicleProject ReadVehicleProjectFile(const VehicleProjectFileLocation& location,
                                                    const std::filesystem::path& data_root = {});
void WriteVehicleProjectFile(const VehicleProject& project, const std::filesystem::path& path);
void WriteVehicleProjectFile(const VehicleProject& project,
                             const VehicleProjectFileLocation& location);

// Write the checked root and its owned models to the snapshot.
void WriteFrozenVehicleProjectFile(const VehicleProject& project,
                                   const VehicleProjectFileLocation& location);

}  // namespace orvd::vehicle_project
