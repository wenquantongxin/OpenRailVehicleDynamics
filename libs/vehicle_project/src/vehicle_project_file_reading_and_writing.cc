#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

#include <filesystem>

#include "strict_json.h"
#include "vehicle_project_json_reading_and_writing.h"

namespace orvd::vehicle_project {

void WriteVehicleProjectFile(const VehicleProject& project,
                             const VehicleProjectFileLocation& location) {
    const std::filesystem::path target = VehicleProjectFilePath(location);
    std::filesystem::path pending = target;
    pending += ".pending";
    configuration::strict_json::WriteJsonFile(
        pending, internal::EncodeVehicleProjectToJson(project), 2);
    std::filesystem::rename(pending, target);
}

VehicleProject ReadVehicleProjectFile(const VehicleProjectFileLocation& location) {
    return internal::DecodeVehicleProjectFromJson(
        configuration::strict_json::ParseStrictJson(configuration::strict_json::ReadWholeFile(
            VehicleProjectFilePath(location), "vehicle project file")));
}

}  // namespace orvd::vehicle_project
