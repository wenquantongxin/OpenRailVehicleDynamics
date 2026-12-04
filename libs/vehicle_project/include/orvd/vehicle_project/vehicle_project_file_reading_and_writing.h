#pragma once

#include <filesystem>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"

namespace orvd::vehicle_project {

// A saved project and a reusable subsystem share one document. Reading an instance
// resolves the referenced model against its declaring file and ignores its run.
// data_file references are resolved against the caller's explicit data root.
// The file format is described in src/vehicle_project_json_reading_and_writing.h.
[[nodiscard]] ProjectDocument ReadProjectDocument(const std::filesystem::path& path,
                                                  const std::filesystem::path& data_root);
void WriteProjectDocument(const ProjectDocument& document, const std::filesystem::path& path);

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

// Append a model to the editable root, retaining shared definitions and their
// imported resources for freezing. Pass an absolute file reference or a data-root
// reference. root_document is the current project file, or empty for a new draft.
// When composing a runnable root, also read the incoming definition's wheel-rail defaults.
std::vector<SubsystemContactDefaults> AppendSubsystemFromFile(
    VehicleProject& project, std::string name, ProjectFileReference definition,
    const std::filesystem::path& root_document, const std::filesystem::path& data_root,
    bool read_contact_defaults = false);

[[nodiscard]] std::filesystem::path SubsystemDefinitionPath(
    const ProjectFileReference& reference, const std::filesystem::path& data_root);

// Reload the referenced models and their resource sources, leaving local draft edits intact.
void ReloadSubsystemDefinitions(VehicleProject& project, const std::filesystem::path& document_file,
                                const std::filesystem::path& data_root);

// Redirect every local instance of the original definition to the saved copy.
// Both paths are canonical. The references written for the copy are file-relative.
bool RedirectSubsystemDefinition(VehicleProject& project, const std::filesystem::path& original,
                                 const std::filesystem::path& copy,
                                 const std::filesystem::path& data_root);

// The editable root retains its read-only subsystem definitions. A self-contained project
// can be opened without supplying a data root. A save writes a pending file next to the
// destination, closes it, then renames it into place.
[[nodiscard]] VehicleProject ReadVehicleProjectFile(const VehicleProjectFileLocation& location,
                                                    const std::filesystem::path& data_root = {});
void WriteVehicleProjectFile(const VehicleProject& project,
                             const VehicleProjectFileLocation& location);

// Write the checked root and its referenced models and resources into the snapshot data root.
void WriteFrozenVehicleProjectFile(const VehicleProject& project,
                                   const VehicleProjectFileLocation& location,
                                   const std::filesystem::path& data_root);

}  // namespace orvd::vehicle_project
