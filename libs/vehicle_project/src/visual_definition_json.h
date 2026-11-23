#pragma once

#include "orvd/vehicle_project/visual_definition.h"
#include "strict_json.h"

namespace orvd::vehicle_project::internal {

[[nodiscard]] VisualDefinition DecodeVisualDefinition(const configuration::strict_json::Json& value,
                                                      const std::string& path);
[[nodiscard]] configuration::strict_json::Json EncodeVisualDefinition(
    const VisualDefinition& visual, const std::string& path);

}  // namespace orvd::vehicle_project::internal
