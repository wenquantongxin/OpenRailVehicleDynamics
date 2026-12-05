#include "orvd/configuration/load_vehicle_contact_record.h"

#include "strict_json.h"
#include "vehicle_contact_record_json_reading_and_writing.h"

namespace orvd::configuration {

VehicleContactRecord LoadVehicleContactRecordFromJsonFile(
    const std::filesystem::path& configuration_path, const std::filesystem::path& data_root) {
    const auto value = strict_json::ParseStrictJson(
        strict_json::ReadWholeFile(configuration_path, "vehicle contact record"));
    return internal::DecodeVehicleContactRecordFromJson(value, "vehicle contact record", data_root);
}

}  // namespace orvd::configuration
