#pragma once

#include <array>
#include <cstddef>
#include <string>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/control/vtt_control_command.h"

namespace orvd::configuration::internal {

multibody_model::FrameHandle BindVttObservationFrame(const multibody_model::MultibodyModel& model,
                                                    const std::string& name, const std::string& field);

class VttControlChannelOrder {
 public:
    VttControlChannelOrder(const AssembledVehicleSystem& assembly,
                           const std::array<std::string, 6>& angles,
                           const std::array<std::string, 12>& torques);
    [[nodiscard]] control::VttControlCommand InSystemOrder(const control::VttControlCommand& command) const;
    [[nodiscard]] control::VttControlCommand InControllerOrder(const system_assembly::HeldInputs& inputs) const;

 private:
    std::array<std::size_t, 6> angles_;
    std::array<std::size_t, 12> torques_;
};

}  // namespace orvd::configuration::internal
