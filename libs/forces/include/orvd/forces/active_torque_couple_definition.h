#pragma once

#include <string>

namespace orvd::forces {

/// One held torque channel.
///
/// The axis provider sets the direction with its body-frame +Y axis. Positive
/// torque acts on the driven body and the opposite torque on the reaction
/// body. The axis provider receives no wrench from the couple.
struct ActiveTorqueCoupleDefinition {
    std::string channel_name;
    std::string axis_provider_body_name;
    std::string driven_body_name;
    std::string reaction_body_name;
};

}  // namespace orvd::forces
