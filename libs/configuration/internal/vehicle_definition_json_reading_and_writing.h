#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "orvd/configuration/vehicle_definition.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

// File declarations own local names. References may address descendant instances.
std::optional<std::string_view> LocalRecordNameError(std::string_view name);
void RequireLocalRecordName(const std::string& name, const std::string& path);
void RequireObjectAddress(std::string_view address, const std::string& path);
void RequireMechanicalFileNames(const strict_json::Json& mechanics, const std::string& path);

strict_json::Json EncodeFe253Parameters(const tyre_road_contact::Fe253Parameters& parameters);

// Encodes and decodes finite records, including incomplete editing states.
// `path` identifies this record within the enclosing JSON document.
VehicleDefinition DecodeVehicleDefinitionFromJson(const strict_json::Json& value,
                                                  const std::string& path,
                                                  const std::filesystem::path& declaring_file = {});
strict_json::Json EncodeVehicleDefinitionToJson(const VehicleDefinition& vehicle,
                                                const std::string& path);

}  // namespace orvd::configuration::internal
