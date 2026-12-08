#pragma once

#include <filesystem>

#include "orvd/configuration/vtt_straight_line_event_session.h"
#include "orvd/control/vtt_straight_line_controller.h"

namespace orvd::configuration {

struct VttStraightLineControllerAsset {
    VttStraightLineBinding binding;
    control::VttStraightLineGains gains;
};

[[nodiscard]] VttStraightLineControllerAsset LoadVttStraightLineControllerFromJsonFile(
    const std::filesystem::path& path);

}  // namespace orvd::configuration
