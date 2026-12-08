#include "orvd/configuration/vtt_control_channel_order.h"

#include <map>
#include <stdexcept>
#include <string_view>

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::configuration::internal {
namespace {

template <std::size_t N, class NameAt>
std::array<std::size_t, N> BindChannels(const std::array<std::string, N>& names,
                                        std::string field, std::size_t count, NameAt name_at) {
    std::map<std::string_view, std::size_t> remaining;
    for (std::size_t i = 0; i < count; ++i) remaining.emplace(name_at(i), i);
    std::array<std::size_t, N> slots;
    for (std::size_t i = 0; i < N; ++i) {
        auto channel = remaining.extract(SolverObjectName(names[i]));
        if (channel.empty())
            throw std::invalid_argument(field + "[" + std::to_string(i) +
                                        "]: no unbound channel named '" + names[i] + "'");
        slots[i] = channel.mapped();
    }
    if (!remaining.empty())
        throw std::invalid_argument(field + ": channel '" + std::string(remaining.begin()->first) +
                                    "' has no binding");
    return slots;
}

}  // namespace

multibody_model::FrameHandle BindVttObservationFrame(const multibody_model::MultibodyModel& model,
                                                    const std::string& name, const std::string& field) {
    try {
        return model.GetFrameByName(SolverObjectName(name));
    } catch (const std::invalid_argument&) {
        throw std::invalid_argument(field + ": no frame named '" + name + "'");
    }
}

VttControlChannelOrder::VttControlChannelOrder(const AssembledVehicleSystem& assembly,
                                               const std::array<std::string, 6>& angles,
                                               const std::array<std::string, 12>& torques) {
    const auto names = assembly.model().angle_parameter_names();
    angles_ = BindChannels(angles, "$.binding.angle_channels", names.size(),
                           [&](std::size_t i) -> std::string_view { return names[i]; });
    const auto* plan = assembly.active_torque_plan();
    const auto count = plan ? static_cast<std::size_t>(plan->channel_count()) : 0;
    torques_ = BindChannels(torques, "$.binding.torque_channels", count,
                            [&](std::size_t i) { return plan->channel_name(static_cast<int>(i)); });
}

control::VttControlCommand VttControlChannelOrder::InSystemOrder(
    const control::VttControlCommand& command) const {
    control::VttControlCommand ordered;
    for (std::size_t i = 0; i < angles_.size(); ++i)
        ordered.angles_radians[angles_[i]] = command.angles_radians[i];
    for (std::size_t i = 0; i < torques_.size(); ++i)
        ordered.torques_newton_metres[torques_[i]] = command.torques_newton_metres[i];
    return ordered;
}

control::VttControlCommand VttControlChannelOrder::InControllerOrder(const system_assembly::HeldInputs& inputs) const {
    control::VttControlCommand ordered;
    for (std::size_t i = 0; i < angles_.size(); ++i)
        ordered.angles_radians[i] = inputs.angles_radians[angles_[i]];
    for (std::size_t i = 0; i < torques_.size(); ++i)
        ordered.torques_newton_metres[i] = inputs.torques_newton_metres[torques_[i]];
    return ordered;
}

}  // namespace orvd::configuration::internal
