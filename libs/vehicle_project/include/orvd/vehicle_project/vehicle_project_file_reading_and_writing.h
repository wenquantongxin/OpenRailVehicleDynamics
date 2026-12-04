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

// The single-layer editing and running entry points. A self-contained project
// can be opened without supplying a data root. A save writes a pending file
// next to the destination, closes it, then renames it into place.
[[nodiscard]] VehicleProject ReadVehicleProjectFile(const VehicleProjectFileLocation& location,
                                                    const std::filesystem::path& data_root = {});
void WriteVehicleProjectFile(const VehicleProject& project,
                             const VehicleProjectFileLocation& location);

}  // namespace orvd::vehicle_project
