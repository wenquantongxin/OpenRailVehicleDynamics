#pragma once

#include <filesystem>

#include "orvd/actuation/vtt_wheel_actuator.h"
#include "orvd/configuration/vtt_ea_mpc_event_session.h"
#include "orvd/control/vtt_ea_mpc.h"

namespace orvd::configuration {

struct VttEaMpcAsset {
    VttEaMpcBinding binding;
    control::VttEaMpcParameters controller;
    actuation::VttWheelActuatorLimits actuator;
};

[[nodiscard]] VttEaMpcAsset LoadVttEaMpcFromJsonFile(const std::filesystem::path& path);

}  // namespace orvd::configuration
