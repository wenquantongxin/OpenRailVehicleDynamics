#include "orvd/configuration/vtt_ea_mpc_event_session.h"

#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"

namespace orvd::configuration {
namespace {

// A rotation about EA up (steering) or left (torque) is negative about ORVD +Z or +Y.
control::VttControlCommand ChangeCommandAxes(control::VttControlCommand value) {
    for (auto& angle : value.angles_radians) angle = -angle;
    for (auto& torque : value.torques_newton_metres) torque = -torque;
    return value;
}

}  // namespace

VttEaMpcEventSession::VttEaMpcEventSession(const AssembledVehicleSystem& assembly, const VttEaMpcBinding& binding,
                                           control::VttEaMpcController controller,
                                           actuation::VttWheelActuatorLimits limits)
    : assembly_(assembly), channels_(assembly, binding.angle_channels, binding.torque_channels),
      controller_(std::move(controller)), limits_(limits) {
    for (std::size_t i = 0; i < frames_.size(); ++i)
        frames_[i] = internal::BindVttObservationFrame(assembly.model(), binding.observation_frames[i],
                                                      "$.binding.observation_frames[" + std::to_string(i) + "]");
    const auto* plan = assembly.tyre_road_contact_force_plan();
    const auto missing_tyre = [&](std::size_t i) {
        return std::invalid_argument("$.binding.tyres[" + std::to_string(i) + "]: no tyre named '" +
                                     binding.tyres[i] + "'");
    };
    if (!plan) throw missing_tyre(0);
    for (std::size_t i = 0; i < tyre_indices_.size(); ++i) {
        try {
            tyre_indices_[i] = plan->tyre_index(SolverObjectName(binding.tyres[i]));
        } catch (const std::invalid_argument&) {
            throw missing_tyre(i);
        }
    }
}

double VttEaMpcEventSession::next_event_time_seconds() const noexcept {
    return static_cast<double>(next_ordinal_) * actuation::kVttActuationPeriodSeconds;
}

VttEaSample VttEaMpcEventSession::Observe(system_assembly::SystemRuntimeContext& accepted) const {
    const auto& system = assembly_.system();
    const auto view = system.GetMultibodyComponentView(accepted, system.multibody_component());
    const auto& context = view.context();
    const auto& model = assembly_.model();
    VttEaSample sample;
    auto& state = sample.observation.planar_state;
    for (std::size_t i = 0; i < frames_.size(); ++i) {
        const auto pose = model.CalcPoseInWorld(context, frames_[i]);
        const auto velocity = model.CalcFrameSpatialVelocityRelativeToWorldExpressedInWorld(context, frames_[i]);
        const auto& linear = velocity.translational_velocity_at_frame_origin_meters_per_second();
        const Eigen::Vector3d forward = pose.rotation().col(0);
        const Eigen::Vector3d forward_dot = velocity.angular_velocity_radians_per_second().cross(forward);
        const double heading = std::atan2(-forward.y(), forward.x());
        const std::size_t q = 3 * i;
        state[q] = pose.translation().x();
        state[q + 1] = -pose.translation().y();
        state[q + 2] = headings_[i] + std::remainder(heading - headings_[i], 2 * std::numbers::pi);
        state[9 + q] = linear.x();
        state[10 + q] = -linear.y();
        state[11 + q] = (forward.y() * forward_dot.x() - forward.x() * forward_dot.y()) /
                        forward.head<2>().squaredNorm();
    }
    sample.observation.applied = ChangeCommandAxes(channels_.InControllerOrder(accepted.held_inputs()));
    const auto& tyres = *assembly_.tyre_road_contact_force_plan();
    const auto fy = accepted.tyre_lateral_forces();
    std::vector<forces::TyreRoadContactObservation> observations(static_cast<std::size_t>(tyres.tyre_count()));
    tyres.CalcObservations(context, fy, observations);
    for (std::size_t i = 0; i < tyre_indices_.size(); ++i) {
        sample.observation.lateral_forces_newtons[i] = fy[tyre_indices_[i]];
        sample.normal_forces_newtons[i] = observations[tyre_indices_[i]].normal_force_newtons;
    }
    return sample;
}

VttEaControlEvent VttEaMpcEventSession::ApplyUpdate(system_assembly::SystemRuntimeContext& accepted,
                                                   const control::VttEaReferencePath& path, double target_speed) {
    if (phase_ == Phase::kAwaitingSynchronization)
        throw std::logic_error("the committed inputs are awaiting backend synchronization");
    if (accepted.time_seconds() != next_event_time_seconds())
        throw std::invalid_argument("accepted time does not equal the next actuation event time");
    phase_ = Phase::kEventDue;
    const auto sample = Observe(accepted);
    std::optional<control::VttEaMpcResult> decision;
    double decision_seconds = 0.0;
    if (next_ordinal_ % 2 == 0) {
        const auto start = std::chrono::steady_clock::now();
        decision = controller_.Step(sample.observation, path, target_speed, memory_);
        decision_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }
    const auto& target = decision ? decision->command : target_;
    const auto& previous = sample.observation.applied;
    control::VttControlCommand applied;
    for (std::size_t i = 0; i < applied.angles_radians.size(); ++i)
        applied.angles_radians[i] =
            actuation::LimitVttSteering(target.angles_radians[i], previous.angles_radians[i], limits_);
    for (std::size_t i = 0; i < applied.torques_newton_metres.size(); ++i) {
        const auto torque = actuation::LimitVttTorque(target.torques_newton_metres[i], previous.torques_newton_metres[i],
                                                     sample.normal_forces_newtons[i], limits_);
        applied.torques_newton_metres[i] = torque.applied;
    }

    const auto ordered = channels_.InSystemOrder(ChangeCommandAxes(applied));
    assembly_.system().SetHeldInputs(accepted, {ordered.angles_radians, ordered.torques_newton_metres});
    if (decision) {
        target_ = decision->command;
        memory_ = std::move(decision->next_state);
    }
    for (std::size_t i = 0; i < headings_.size(); ++i) headings_[i] = sample.observation.planar_state[3 * i + 2];
    phase_ = Phase::kAwaitingSynchronization;
    return {next_ordinal_++, accepted.time_seconds(), decision.has_value(), sample, target_, applied, decision_seconds};
}

void VttEaMpcEventSession::ConfirmBackendSynchronized() {
    if (phase_ != Phase::kAwaitingSynchronization)
        throw std::logic_error("no committed inputs are awaiting backend synchronization");
    phase_ = Phase::kReadyToAdvance;
}

void VttEaMpcEventSession::RequireReadyToAdvance() const {
    if (phase_ != Phase::kReadyToAdvance)
        throw std::logic_error("advance requires a committed control event and synchronized backend");
}

}  // namespace orvd::configuration
