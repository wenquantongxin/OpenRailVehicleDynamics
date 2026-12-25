#pragma once

#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <span>
#include <string_view>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/integrators/system_continuous_state_advancer.h"

namespace orvd::vehicle_simulation {

// Accumulated integration work. Only a successful backend construction or
// reinitialization starts an epoch; ordinary public calls do not reset it.
class IntegrationWorkLedger final {
   public:
    using Statistics = integrators::ContinuousStateIntegrationStatistics;

    IntegrationWorkLedger() = default;
    explicit IntegrationWorkLedger(bool integration_required)
        : integration_required_(integration_required) {}
    [[nodiscard]] bool integration_required() const noexcept { return integration_required_; }

    void BeginEpoch(const Statistics& current);
    void Capture(const Statistics& current);

    [[nodiscard]] const Statistics& total_statistics() const noexcept {
        return total_;
    }
    [[nodiscard]] std::uint64_t total_right_hand_side_evaluation_count() const;
    [[nodiscard]] std::uint64_t epoch_count() const noexcept { return epoch_count_; }

   private:
    bool integration_required_{true};
    Statistics total_{};
    Statistics accounted_{};
    std::uint64_t epoch_count_{};
};

struct IntegrationTimings final {
    double backend_construction_wall_seconds{};
    double advance_wall_seconds{};
    double synchronization_wall_seconds{};
    // What the advances measured of the wheel-rail contact, where the
    // configuration asked for it. These seconds lie within the advances and
    // are no part of the total.
    std::optional<integrators::WheelRailContactTimings> wheel_rail_contact;

    [[nodiscard]] double total_wall_seconds() const noexcept;
};

// The diagnostic and accumulated work describe the same failed advancement attempt.
struct IntegrationFailure {
    const char* phase;
    double requested_terminal_time_seconds;
    double requested_stop_time_seconds;
    double last_accepted_time_seconds;
    std::exception_ptr cause;
    const IntegrationWorkLedger& work;
    const IntegrationTimings& timings;
};

[[nodiscard]] integrators::SystemIntegrationConfiguration MakeVehicleIntegrationConfiguration(
    const configuration::IntegrationParameters& parameters,
    const system_assembly::SystemInstance& system);

// Borrows the system and its accepted context for one integration attempt.
class VehicleIntegration final {
 public:
    VehicleIntegration(
        integrators::SystemIntegrationConfiguration configuration,
        const configuration::AssembledVehicleSystem& assembled,
        system_assembly::SystemRuntimeContext& accepted,
        double requested_terminal_time_seconds,
        std::function<void(const IntegrationFailure&)> record_failure);
    VehicleIntegration(
        integrators::SystemIntegrationConfiguration configuration,
        const system_assembly::SystemInstance& system, const system_assembly::CompiledSystemPlan& plan,
        system_assembly::SystemRuntimeContext& accepted, double requested_terminal_time_seconds,
        std::function<void(const IntegrationFailure&)> record_failure);
    VehicleIntegration(const VehicleIntegration&) = delete;
    VehicleIntegration& operator=(const VehicleIntegration&) = delete;

    /// Returns one column per sample time. With an empty state, progress follows
    /// those times and the accepted context reaches stop without numerical work.
    ///
    /// A system with constraints may stop next to a singular position of theirs.
    /// The columns of the sample times it has reached then come back alone,
    /// stopped_by_constraints() says why, and the accepted context holds the end
    /// of the last step. Every column of such a system meets the constraints:
    /// the samples between the ends of steps are closed like these, by as much
    /// as reading them off the dense output had left them open.
    Eigen::MatrixXd Advance(double stop, std::span<const double> sample_times,
                            const std::function<void(double)>& on_accepted_step = {});
    [[nodiscard]] const std::optional<std::string>& stopped_by_constraints() const {
        return stopped_by_constraints_;
    }
    void Synchronize();
    [[nodiscard]] std::string_view method_identifier() const noexcept;
    [[nodiscard]] const IntegrationWorkLedger& ledger() const { return ledger_; }
    [[nodiscard]] const IntegrationTimings& timings() const { return timings_; }

 private:
    void Capture();
    void RecordFailure(const char* phase, double target, std::exception_ptr error);
    std::function<void(const IntegrationFailure&)> record_failure_;
    const system_assembly::SystemInstance& system_;
    system_assembly::SystemRuntimeContext& accepted_;
    double requested_terminal_time_seconds_;
    IntegrationWorkLedger ledger_;
    IntegrationTimings timings_;
    std::unique_ptr<integrators::SystemContinuousStateAdvancer> advancer_;
    std::optional<std::string> stopped_by_constraints_;
};

}  // namespace orvd::vehicle_simulation
