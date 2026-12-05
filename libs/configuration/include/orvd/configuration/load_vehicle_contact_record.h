#pragma once

#include <filesystem>

#include "orvd/configuration/vehicle_contact_record.h"

namespace orvd::configuration {

// Loads the contact record and its wheel profile points. The record's
// profile_path is relative to data_root.
//
// Refuses duplicate, unknown or missing keys, wrong types, non-finite numbers
// and unknown enumeration values. The mechanical definition is not an input:
// its names and joint geometry are checked when the declaration is bound to it.
// Contact models validate the physical computation parameters when assembled.
//
// Throws std::runtime_error when the file cannot be read and
// std::invalid_argument when the document does not describe this record.
[[nodiscard]] VehicleContactRecord LoadVehicleContactRecordFromJsonFile(
    const std::filesystem::path& configuration_path, const std::filesystem::path& data_root);

}  // namespace orvd::configuration
