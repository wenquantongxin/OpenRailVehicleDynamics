#include "orvd/vehicle_simulation/vehicle_integration.h"

#include "integration_timing.h"
#include "orvd/multibody_constraints/multibody_constraints.h"

#include <exception>
#include <optional>
#include <utility>

namespace orvd::vehicle_simulation {
namespace {

auto MakeOdeMethodConfiguration(const configuration::OdeIntegrationParameters& ode,
                                integrators::ContinuousStateErrorTolerances tolerances)
    -> integrators::SystemIntegrationMethodConfiguration {
    switch (ode.method) {
        case configuration::OdeIntegrationMethod::kCvodeBdf2:
            return integrators::CvodeBdf2Configuration{
                std::move(tolerances), ode.jacobian_increment_rule};
        case configuration::OdeIntegrationMethod::kCvodeBdf5:
            return integrators::CvodeBdf5Configuration{
                std::move(tolerances), ode.jacobian_increment_rule};
        case configuration::OdeIntegrationMethod::kRadau5:
            return integrators::Radau5Configuration{std::move(tolerances)};
    }
    std::unreachable();
}
}  // namespace

integrators::SystemIntegrationConfiguration MakeVehicleIntegrationConfiguration(
    const configuration::IntegrationParameters& parameters,
    const system_assembly::SystemInstance& system) {
    const auto families = configuration::DescribeIntegrationStates(system);
    configuration::RequireValidIntegrationForStates(parameters, families);
    const auto& states = system.internal_state_layout();
    const auto budget = parameters.maximum_internal_steps_per_advance;
    if (const auto* newmark = std::get_if<configuration::NewmarkIntegrationParameters>(
            &parameters.method)) {
        const double step_seconds = configuration::IntegrationStepSeconds(newmark->step_size_nanoseconds);
        const auto& solver = newmark->newton;
        const auto coordinates = [](std::size_t count, const configuration::CoordinateNewtonParameters& group)
            -> std::optional<integrators::CoordinateNewtonScales> {
            if (!count) return std::nullopt;
            return integrators::CoordinateNewtonScales{
                *group.position_correction, *group.velocity_correction,
                *group.acceleration_residual, *group.acceleration_reference};
        };
        using Force = configuration::ForceNewtonParameters;
        const auto expand = [&](auto member) {
            Eigen::VectorXd values(states.size());
            const auto fill = [&](auto range, const auto& scale) {
                if (range.size) values.segment(range.start, range.size).setConstant(*scale);
            };
            fill(states.series_force, solver.series_force.*member);
            fill(states.tyre_lateral_force, solver.tyre_lateral_force.*member);
            return values;
        };
        return integrators::SystemIntegrationConfiguration{
            integrators::NewmarkConfiguration{
                step_seconds, {solver.maximum_iterations,
                               coordinates(families.translation, solver.translation),
                               coordinates(families.angle, solver.angle),
                               coordinates(families.quaternion, solver.quaternion),
                               expand(&Force::correction), expand(&Force::residual), expand(&Force::reference)}},
            budget};
    }
    if (const auto* zhai = std::get_if<configuration::ZhaiIntegrationParameters>(
            &parameters.method)) {
        const double step_seconds = configuration::IntegrationStepSeconds(zhai->step_size_nanoseconds);
        return integrators::SystemIntegrationConfiguration{
            integrators::ZhaiConfiguration{step_seconds}, budget};
    }
    const auto& ode = std::get<configuration::OdeIntegrationParameters>(parameters.method);
    Eigen::VectorXd absolute(system.continuous_state_size());
    const auto fill = [&](system_assembly::SystemContinuousStateRange range, std::optional<double> value) {
        if (range.size()) absolute.segment(range.start(), range.size()).setConstant(*value);
    };
    fill(system.generalized_positions_state_range(), ode.generalized_position_absolute_tolerance);
    fill(system.generalized_velocities_state_range(), ode.generalized_velocity_absolute_tolerance);
    fill(system.series_spring_damper_force_state_range(), ode.series_force_absolute_tolerance_newtons);
    fill(system.tyre_lateral_force_state_range(), ode.tyre_lateral_force_absolute_tolerance_newtons);
    return integrators::SystemIntegrationConfiguration{
        MakeOdeMethodConfiguration(ode, {ode.relative_tolerance, std::move(absolute)}), budget};
}

VehicleIntegration::VehicleIntegration(
    integrators::SystemIntegrationConfiguration config,
    const configuration::AssembledVehicleSystem& assembled,
    system_assembly::SystemRuntimeContext& accepted, double terminal,
    std::function<void(const IntegrationFailure&)> record_failure)
    : VehicleIntegration(std::move(config), assembled.system(), assembled.compiled_plan(),
                         accepted, terminal, std::move(record_failure)) {}

VehicleIntegration::VehicleIntegration(
    integrators::SystemIntegrationConfiguration config,
    const system_assembly::SystemInstance& system, const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& accepted, double terminal,
    std::function<void(const IntegrationFailure&)> record_failure)
    : record_failure_(std::move(record_failure)), system_(system), accepted_(accepted),
      requested_terminal_time_seconds_(terminal), ledger_(system.continuous_state_size() != 0) {
    if (!ledger_.integration_required()) return;
    try {
        {
            ScopedIntegrationTimer timer(timings_.backend_construction_wall_seconds);
            advancer_ = std::make_unique<integrators::SystemContinuousStateAdvancer>(
                system, plan, accepted,
                std::move(config), integrators::NoCallTimeAppliedForces{});
        }
        ledger_.BeginEpoch(advancer_->integration_statistics());
        timings_.wheel_rail_contact = advancer_->wheel_rail_contact_timings();
    } catch (...) {
        RecordFailure("construction", terminal, std::current_exception());
        throw;
    }
}

std::string_view VehicleIntegration::method_identifier() const noexcept {
    return advancer_ ? advancer_->method_identifier() : "none";
}

std::optional<integrators::EffectiveIntegrationSettings> VehicleIntegration::effective_settings() const {
    if (!advancer_) return std::nullopt;
    return advancer_->effective_settings();
}

void VehicleIntegration::Capture() {
    ledger_.Capture(advancer_->integration_statistics());
    timings_.wheel_rail_contact = advancer_->wheel_rail_contact_timings();
}

Eigen::MatrixXd VehicleIntegration::Advance(
    double stop, std::span<const double> sample_times,
    const std::function<void(double)>& on_accepted_step) {
    return AdvanceAndSample(stop, sample_times, on_accepted_step, false);
}

Eigen::MatrixXd VehicleIntegration::AdvanceAsFarAsConstraintsAllow(
    double stop, std::span<const double> sample_times,
    const std::function<void(double)>& on_accepted_step) {
    return AdvanceAndSample(stop, sample_times, on_accepted_step, true);
}

Eigen::MatrixXd VehicleIntegration::AdvanceAndSample(
    double stop, std::span<const double> sample_times,
    const std::function<void(double)>& on_accepted_step, bool constraints_may_stop_it) {
    try {
        if (!advancer_) {
            integrators::RequireValidStateSampleTimes(accepted_.time_seconds(), stop, sample_times);
            if (on_accepted_step) {
                for (double time : sample_times.subspan(1)) on_accepted_step(time);
            }
            system_.SetTimeAndContinuousState(accepted_, stop, Eigen::VectorXd{});
            return Eigen::MatrixXd(0, static_cast<Eigen::Index>(sample_times.size()));
        }
        Eigen::MatrixXd states;
        stopped_by_constraints_.reset();
        {
            ScopedIntegrationTimer timer(timings_.advance_wall_seconds);
            try {
                states = advancer_->AdvanceToWithDenseStateSamples(stop, sample_times,
                                                                   on_accepted_step);
            } catch (integrators::AdvanceStoppedByConstraints& stopped) {
                if (!constraints_may_stop_it) throw;
                stopped_by_constraints_ = stopped.what();
                states = std::move(stopped.state_samples);
            }
            if (const auto* constraints = system_.constraints()) {
                // Between the ends of steps a sample is read off a polynomial and meets the
                // constraints only as closely as that follows the motion. The first column is the
                // state the advance started from and the last, of an advance that reached its
                // stop, the end of a step: these two stay as they were accepted.
                const auto context = system_.CreateDefaultRuntimeContext(0.0);
                system_.CopyContextLocalData(accepted_, *context);
                const auto component =
                    system_.GetMultibodyComponentView(*context, system_.multibody_component());
                auto& workspace = *component.constraint_workspace();
                const Eigen::Index read_off =
                    states.cols() - (stopped_by_constraints_.has_value() ? 0 : 1);
                for (Eigen::Index column = 1; column < read_off; ++column) {
                    system_.SetTimeAndContinuousState(
                        *context, sample_times[static_cast<std::size_t>(column)],
                        states.col(column));
                    constraints->ClosePositions(component.context(), workspace);
                    constraints->CloseVelocities(component.context(), workspace);
                    system_.CopyContinuousState(*context, states.col(column));
                }
            }
        }
        Capture();
        return states;
    } catch (...) {
        RecordFailure("advance", stop, std::current_exception());
        throw;
    }
}

void VehicleIntegration::Synchronize() {
    if (!advancer_) return;
    try {
        Capture();
        {
            ScopedIntegrationTimer timer(timings_.synchronization_wall_seconds);
            advancer_->SynchronizeAfterAcceptedContextChange();
        }
        ledger_.BeginEpoch(advancer_->integration_statistics());
        timings_.wheel_rail_contact = advancer_->wheel_rail_contact_timings();
    } catch (...) {
        RecordFailure("synchronization", accepted_.time_seconds(), std::current_exception());
        throw;
    }
}

void VehicleIntegration::RecordFailure(
    const char* phase, double target, std::exception_ptr error) {
    if (advancer_) Capture();
    std::optional<integrators::EffectiveIntegrationSettings> settings;
    try {
        settings = effective_settings();
    } catch (...) {
        // Copying the settings must not replace the integration failure.
    }
    record_failure_({phase, requested_terminal_time_seconds_, target, accepted_.time_seconds(),
                     error, ledger_, timings_, settings ? &*settings : nullptr});
}

}  // namespace orvd::vehicle_simulation
