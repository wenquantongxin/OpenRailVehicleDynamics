#pragma once

#include <string>

#include "orvd/configuration/vehicle_contact_record.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

// Object paths are supplied by the containing document, for example $.contact_record.
// Finite intermediate values and incomplete identifiers are preserved.
[[nodiscard]] VehicleContactDeclaration DecodeContactDeclaration(const strict_json::Json& value,
                                                                 const std::string& path);
[[nodiscard]] VehicleWheelContactConfiguration DecodeContactWheel(const strict_json::Json& value,
                                                                  const std::string& path);
[[nodiscard]] VehicleContactComputationSettings DecodeContactComputation(
    const strict_json::Json& value, const std::string& path);
[[nodiscard]] strict_json::Json EncodeContactDeclaration(
    const VehicleContactDeclaration& declaration, const std::string& path);
[[nodiscard]] strict_json::Json EncodeContactParameters(
    const VehicleWheelContactConfiguration& wheel,
    const VehicleContactComputationSettings& computation, const std::string& path);
[[nodiscard]] VehicleContactRecord DecodeVehicleContactRecordFromJson(
    const strict_json::Json& value, const std::string& path);
[[nodiscard]] strict_json::Json EncodeVehicleContactRecordToJson(const VehicleContactRecord& record,
                                                                 const std::string& path);

}  // namespace orvd::configuration::internal
