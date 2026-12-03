#pragma once

#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/integrators/system_continuous_state_advancer.h"

namespace orvd::vehicle_simulation {

// Accumulated integration work. Only a successful backend construction or
// reinitialization starts an epoch; ordinary public calls do not reset it.
class IntegrationWorkLedger final {
   public:
    using Statistics = integrators::ContinuousStateIntegrationStatistics;

    void BeginEpoch(const Statistics& current);
    void Capture(const Statistics& current);

    // Preserve known work if reading a backend snapshot or accounting for it
    // failed. A later successful read does not restore those missing statistics.
    void MarkStatisticsUnavailable(std::string detail);

    [[nodiscard]] const Statistics& total_statistics() const noexcept {
        return total_;
    }
    [[nodiscard]] std::uint64_t total_right_hand_side_evaluation_count() const;
    [[nodiscard]] std::uint64_t epoch_count() const noexcept { return epoch_count_; }
    [[nodiscard]] bool statistics_available() const noexcept { return available_; }
    [[nodiscard]] bool statistics_complete() const noexcept {
        return available_ && complete_;
    }
    [[nodiscard]] const std::vector<std::string>& statistics_errors() const noexcept {
        return errors_;
    }

   private:
    void Account(const Statistics& current, bool begin_epoch);

    Statistics total_{};
    Statistics accounted_{};
    std::optional<int> worker_identity_;
    std::uint64_t epoch_count_{};
    bool available_{};
    bool complete_{true};
    std::vector<std::string> errors_;
};

struct IntegrationTimings final {
    double backend_construction_wall_seconds{};
    double advance_wall_seconds{};
    double synchronization_wall_seconds{};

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

// The method parameters store fixed or nominal integration steps in integer nanoseconds.
[[nodiscard]] constexpr double IntegrationStepSeconds(std::uint64_t step_size_nanoseconds) {
    return static_cast<double>(step_size_nanoseconds) * 1e-9;
}

[[nodiscard]] integrators::SystemIntegrationConfiguration MakeVehicleIntegrationConfiguration(
    const configuration::IntegrationParameters& parameters,
    const system_assembly::SystemInstance& system);

// One uninterrupted passive advance, including its exact initial and accepted terminal states.
struct PassiveVehicleTrajectory {
    Eigen::MatrixXd sampled_states;
    Eigen::VectorXd accepted_terminal_state;
};

// Borrows the system and its accepted context for one integration attempt.
class VehicleIntegration final {
 public:
    VehicleIntegration(
        integrators::SystemIntegrationConfiguration configuration,
        const configuration::AssembledVehicleSystem& assembled,
        system_assembly::SystemRuntimeContext& accepted,
        double requested_terminal_time_seconds, std::string_view expected_method_identifier,
        std::function<void(const IntegrationFailure&)> record_failure);
    VehicleIntegration(const VehicleIntegration&) = delete;
    VehicleIntegration& operator=(const VehicleIntegration&) = delete;

    Eigen::MatrixXd Advance(double stop, std::span<const double> sample_times);
    [[nodiscard]] PassiveVehicleTrajectory AdvancePassiveWindow(
        std::span<const double> sample_times,
        const Eigen::Ref<const Eigen::VectorXd>& initial_state);
    void Synchronize();
    [[nodiscard]] std::string_view method_identifier() const noexcept;
    [[nodiscard]] const IntegrationWorkLedger& ledger() const { return ledger_; }
    [[nodiscard]] const IntegrationTimings& timings() const { return timings_; }

 private:
    void Capture();
    void RecordFailure(const char* phase, double target, std::exception_ptr error) noexcept;
    std::function<void(const IntegrationFailure&)> record_failure_;
    const system_assembly::SystemInstance& system_;
    system_assembly::SystemRuntimeContext& accepted_;
    double requested_terminal_time_seconds_;
    IntegrationWorkLedger ledger_;
    IntegrationTimings timings_;
    std::unique_ptr<integrators::SystemContinuousStateAdvancer> advancer_;
};

}  // namespace orvd::vehicle_simulation
