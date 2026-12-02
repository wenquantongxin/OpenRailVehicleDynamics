#pragma once

#include "orvd/wheel_rail_contact/profile_points.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

wheel_rail_contact::ProfilePoints DecodeProfilePoints(const strict_json::Json& value,
                                                      const std::string& path);
strict_json::Json EncodeProfilePoints(const wheel_rail_contact::ProfilePoints& profile);

}  // namespace orvd::configuration::internal
