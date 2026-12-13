#include "orvd/vehicle_simulation/vehicle_integration.h"

#include "integration_timing.h"

#include <exception>
#include <utility>

namespace orvd::vehicle_simulation {
namespace {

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
    const auto& states = system.internal_state_layout();
    configuration::RequireValidIntegrationParameters(
        parameters, states.series_force.size != 0, states.tyre_lateral_force.size != 0);
    const auto budget = parameters.maximum_internal_steps_per_advance;
    if (const auto* newmark = std::get_if<configuration::NewmarkIntegrationParameters>(
            &parameters.method)) {
        const double step_seconds = configuration::IntegrationStepSeconds(newmark->step_size_nanoseconds);
        const auto& solver = newmark->newton;
        using Scales = configuration::ForceNewtonScales;
        const auto expand = [&](auto member) {
            Eigen::VectorXd values(states.size());
            const auto fill = [&](auto range, const auto& scale) {
                if (range.size) values.segment(range.start, range.size).setConstant(*scale);
            };
            fill(states.series_force, solver.force.*member);
            fill(states.tyre_lateral_force, solver.tyre.*member);
            return values;
        };
        return integrators::SystemIntegrationConfiguration{
            integrators::NewmarkConfiguration{
                step_seconds, {solver.maximum_iterations, solver.translation, solver.angle, solver.quaternion,
                               expand(&Scales::correction), expand(&Scales::residual),
                               expand(&Scales::reference)}},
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
    const auto fill = [&](system_assembly::SystemContinuousStateRange range, double value) {
        absolute.segment(range.start(), range.size()).setConstant(value);
    };
    fill(system.generalized_positions_state_range(), ode.generalized_position_absolute_tolerance);
    fill(system.generalized_velocities_state_range(), ode.generalized_velocity_absolute_tolerance);
    if (states.series_force.size)
        fill(system.series_spring_damper_force_state_range(), *ode.series_force_absolute_tolerance_newtons);
    if (states.tyre_lateral_force.size)
        fill(system.tyre_lateral_force_state_range(), *ode.tyre_lateral_force_absolute_tolerance_newtons);
    return integrators::SystemIntegrationConfiguration{
        MakeOdeMethodConfiguration(ode.method, {ode.relative_tolerance, std::move(absolute)}), budget};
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
    } catch (...) {
        RecordFailure("construction", terminal, std::current_exception());
        throw;
    }
}

std::string_view VehicleIntegration::method_identifier() const noexcept {
    return advancer_ ? advancer_->method_identifier() : "none";
}

void VehicleIntegration::Capture() {
    ledger_.Capture(advancer_->integration_statistics());
}

Eigen::MatrixXd VehicleIntegration::Advance(
    double stop, std::span<const double> sample_times,
    const std::function<void(double)>& on_accepted_step) {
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
    if (!advancer_) return;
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
