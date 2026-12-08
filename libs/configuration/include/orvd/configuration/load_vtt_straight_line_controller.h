#pragma once

#include <filesystem>

#include "orvd/configuration/vtt_control_event_session.h"
#include "orvd/control/vtt_straight_line_controller.h"

namespace orvd::configuration {

struct VttStraightLineControllerAsset {
    VttControlBinding binding;
    control::VttStraightLineGains gains;
};

[[nodiscard]] VttStraightLineControllerAsset LoadVttStraightLineControllerFromJsonFile(
    const std::filesystem::path& path);

}  // namespace orvd::configuration
