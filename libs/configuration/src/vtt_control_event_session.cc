#include "orvd/configuration/vtt_control_event_session.h"

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "orvd/multibody_model/multibody_evaluation_context.h"

namespace orvd::configuration {

VttControlEventSession::VttControlEventSession(const AssembledVehicleSystem& assembly,
                                               const VttControlBinding& binding,
                                               control::VttStraightLineController controller)
    : assembly_(assembly),
      frame_(internal::BindVttObservationFrame(assembly.model(), binding.observation_frame,
                                              "$.binding.observation_frame")),
      channels_(assembly, binding.angle_channels, binding.torque_channels), controller_(std::move(controller)) {}

double VttControlEventSession::next_event_time_seconds() const noexcept {
    return static_cast<double>(next_ordinal_) * control::kVttControlPeriodSeconds;
}

VttControlObservation VttControlEventSession::Observe(system_assembly::SystemRuntimeContext& accepted,
                                                      VttReferenceLine line) const {
    const auto& system = assembly_.system();
    const auto view = system.GetMultibodyComponentView(accepted, system.multibody_component());
    const auto& model = assembly_.model();
    const auto pose = model.CalcPoseInWorld(view.context(), frame_);
    const auto velocity = model.CalcFrameSpatialVelocityRelativeToWorldExpressedInWorld(view.context(), frame_);
    const auto& v = velocity.translational_velocity_at_frame_origin_meters_per_second();
    const Eigen::Vector2d forward = pose.rotation().col(0).head<2>();
    const double heading = std::atan2(forward.y(), forward.x());
    const Eigen::Vector2d right{-std::sin(line.heading_radians), std::cos(line.heading_radians)};
    return {forward.dot(v.head<2>()) / forward.norm(), right.dot(pose.translation().head<2>()) - line.offset_meters,
            std::remainder(heading - line.heading_radians, 2 * std::numbers::pi)};
}

VttControlEvent VttControlEventSession::ApplyUpdate(system_assembly::SystemRuntimeContext& accepted,
                                                    VttReferenceLine line, double target_speed) {
    if (phase_ == Phase::kAwaitingSynchronization)
        throw std::logic_error("the committed inputs are awaiting backend synchronization");
    if (accepted.time_seconds() != next_event_time_seconds())
        throw std::invalid_argument("accepted time does not equal the next control event time");

    phase_ = Phase::kEventDue;
    const auto observation = Observe(accepted, line);
    const auto result = controller_.Step(observation.forward_speed_meters_per_second,
                                         observation.lateral_error_meters, observation.heading_error_radians,
                                         target_speed, memory_);
    const auto ordered = channels_.InSystemOrder(result.command);
    assembly_.system().SetHeldInputs(accepted, {ordered.angles_radians, ordered.torques_newton_metres});
    memory_ = result.next_state;
    phase_ = Phase::kAwaitingSynchronization;
    return {next_ordinal_++, accepted.time_seconds(), observation, result.command};
}

void VttControlEventSession::ConfirmBackendSynchronized() {
    if (phase_ != Phase::kAwaitingSynchronization)
        throw std::logic_error("no committed inputs are awaiting backend synchronization");
    phase_ = Phase::kReadyToAdvance;
}

void VttControlEventSession::RequireReadyToAdvance() const {
    if (phase_ != Phase::kReadyToAdvance)
        throw std::logic_error("advance requires a committed control event and synchronized backend");
}

}  // namespace orvd::configuration
