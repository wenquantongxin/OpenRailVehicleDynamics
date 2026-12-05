#pragma once

#include <filesystem>
#include <string>

#include "orvd/configuration/vehicle_contact_record.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

// The project stores declarations and parameters separately. Library contact
// records also bind the wheel to a profile file relative to data_root.
[[nodiscard]] VehicleContactDeclaration DecodeContactDeclaration(const strict_json::Json& value,
                                                                 const std::string& path);
[[nodiscard]] VehicleWheelContactConfiguration DecodeProjectWheel(const strict_json::Json& value,
                                                                  const std::string& path);
[[nodiscard]] VehicleContactComputationSettings DecodeContactComputation(
    const strict_json::Json& value, const std::string& path);
[[nodiscard]] strict_json::Json EncodeContactDeclaration(
    const VehicleContactDeclaration& declaration, const std::string& path);
[[nodiscard]] strict_json::Json EncodeContactParameters(
    const VehicleWheelContactConfiguration& wheel,
    const VehicleContactComputationSettings& computation, const std::string& path);
[[nodiscard]] VehicleContactRecord DecodeVehicleContactRecordFromJson(
    const strict_json::Json& value, const std::string& path, const std::filesystem::path& data_root);

}  // namespace orvd::configuration::internal
