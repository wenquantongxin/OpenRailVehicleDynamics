#include "orvd/vehicle_simulation/vehicle_integration.h"

#include "integration_timing.h"

#include <exception>
#include <utility>

namespace orvd::vehicle_simulation {
namespace {

integrators::ContinuousStateErrorTolerances PhysicalTolerances(
    const system_assembly::SystemInstance& system, double relative, double position,
    double velocity, double force) {
    Eigen::VectorXd absolute(system.continuous_state_size());
    const auto q = system.generalized_positions_state_range();
    const auto v = system.generalized_velocities_state_range();
    const auto z = system.series_spring_damper_force_state_range();
    absolute.segment(q.start(), q.size()).setConstant(position);
    absolute.segment(v.start(), v.size()).setConstant(velocity);
    absolute.segment(z.start(), z.size()).setConstant(force);
    return {relative, std::move(absolute)};
}

auto MakeOdeMethodConfiguration(configuration::OdeIntegrationMethod recipe,
                                integrators::ContinuousStateErrorTolerances tolerances)
    -> integrators::SystemIntegrationMethodConfiguration {
    switch (recipe) {
        case configuration::OdeIntegrationMethod::kCvodeBdf2:
            return integrators::CvodeBdf2Configuration{std::move(tolerances)};
        case configuration::OdeIntegrationMethod::kCvodeBdf5:
            return integrators::CvodeBdf5Configuration{std::move(tolerances)};
        case configuration::OdeIntegrationMethod::kRadau5:
            return integrators::Radau5Configuration{std::move(tolerances)};
    }
    std::unreachable();
}
}  // namespace

integrators::SystemIntegrationConfiguration MakeVehicleIntegrationConfiguration(
    const configuration::IntegrationParameters& parameters,
    const system_assembly::SystemInstance& system) {
    const auto budget = parameters.maximum_internal_steps_per_advance;
    if (const auto* newmark = std::get_if<configuration::NewmarkIntegrationParameters>(
            &parameters.method)) {
        const double step_seconds = configuration::IntegrationStepSeconds(newmark->step_size_nanoseconds);
        return integrators::SystemIntegrationConfiguration{
            integrators::NewmarkConfiguration{step_seconds, newmark->newton}, budget};
    }
    if (const auto* zhai = std::get_if<configuration::ZhaiIntegrationParameters>(
            &parameters.method)) {
        const double step_seconds = configuration::IntegrationStepSeconds(zhai->step_size_nanoseconds);
        return integrators::SystemIntegrationConfiguration{
            integrators::ZhaiConfiguration{step_seconds}, budget};
    }
    const auto& ode = std::get<configuration::OdeIntegrationParameters>(parameters.method);
    return integrators::SystemIntegrationConfiguration{
        MakeOdeMethodConfiguration(
            ode.method, PhysicalTolerances(system, ode.relative_tolerance,
                                           ode.generalized_position_absolute_tolerance,
                                           ode.generalized_velocity_absolute_tolerance,
                                           ode.series_force_absolute_tolerance_newtons)),
        budget};
}

VehicleIntegration::VehicleIntegration(
    integrators::SystemIntegrationConfiguration config,
    const configuration::AssembledVehicleSystem& assembled,
    system_assembly::SystemRuntimeContext& accepted, double terminal,
    std::function<void(const IntegrationFailure&)> record_failure)
    : record_failure_(std::move(record_failure)),
      accepted_(accepted), requested_terminal_time_seconds_(terminal) {
    try {
        {
            ScopedIntegrationTimer timer(timings_.backend_construction_wall_seconds);
            advancer_ = std::make_unique<integrators::SystemContinuousStateAdvancer>(
                assembled.system(), assembled.compiled_plan(), accepted,
                std::move(config), integrators::NoCallTimeAppliedForces{});
        }
        ledger_.BeginEpoch(advancer_->integration_statistics());
    } catch (...) {
        RecordFailure("construction", terminal, std::current_exception());
        throw;
    }
}

std::string_view VehicleIntegration::method_identifier() const noexcept {
    return advancer_->method_identifier();
}

void VehicleIntegration::Capture() {
    ledger_.Capture(advancer_->integration_statistics());
}

Eigen::MatrixXd VehicleIntegration::Advance(
    double stop, std::span<const double> sample_times,
    const std::function<void(double)>& on_accepted_step) {
    try {
        Eigen::MatrixXd states;
        {
            ScopedIntegrationTimer timer(timings_.advance_wall_seconds);
            states = advancer_->AdvanceToWithDenseStateSamples(stop, sample_times, on_accepted_step);
        }
        Capture();
        return states;
    } catch (...) {
        RecordFailure("advance", stop, std::current_exception());
        throw;
    }
}

void VehicleIntegration::Synchronize() {
    try {
        Capture();
        {
            ScopedIntegrationTimer timer(timings_.synchronization_wall_seconds);
            advancer_->SynchronizeAfterAcceptedContextChange();
        }
        ledger_.BeginEpoch(advancer_->integration_statistics());
    } catch (...) {
        RecordFailure("synchronization", accepted_.time_seconds(), std::current_exception());
        throw;
    }
}

void VehicleIntegration::RecordFailure(
    const char* phase, double target, std::exception_ptr error) {
    if (advancer_) Capture();
    record_failure_({phase, requested_terminal_time_seconds_, target, accepted_.time_seconds(),
                     error, ledger_, timings_});
}

}  // namespace orvd::vehicle_simulation
