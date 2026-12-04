#include "orvd/vehicle_simulation/continuous_state_writer.h"

#include <cstdint>
#include <iomanip>
#include <limits>
#include <string>

#include <nlohmann/json.hpp>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "passive_simulation_metadata.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {
ContinuousStateWriter::ContinuousStateWriter(
    const std::filesystem::path& path, const orvd::configuration::SimulationSampleClock& clock,
    std::span<const double> sample_times_seconds, int nq, int nv, int nz)
    : clock_(clock), sample_times_seconds_(sample_times_seconds),
      output_(OpenSimulationResultFile(path)) {
    output_ << std::setprecision(std::numeric_limits<double>::max_digits10);
    WriteSampleColumns(output_);
    for (int i = 0; i < nq; ++i) output_ << '\t' << kPositionColumnPrefix << i;
    for (int i = 0; i < nv; ++i) output_ << '\t' << kVelocityColumnPrefix << i;
    for (int i = 0; i < nz; ++i) output_ << '\t' << kInternalStateColumnPrefix << i;
    output_ << '\n';
}

void ContinuousStateWriter::Append(
    std::size_t sample_index,
    const Eigen::Ref<const Eigen::VectorXd>& physical_state) {
    output_ << sample_index << '\t'
            << clock_.TargetTimeNanoseconds(static_cast<std::uint64_t>(sample_index))
            << '\t' << sample_times_seconds_[sample_index];
    for (double value : physical_state) output_ << '\t' << value;
    output_ << '\n';
}

void ContinuousStateWriter::Close() {
    output_.close();
}

void WriteContinuousStates(
    const std::filesystem::path& path, const orvd::configuration::SimulationSampleClock& clock,
    std::span<const double> sample_times_seconds,
    const Eigen::Ref<const Eigen::MatrixXd>& continuous_states,
    int nq, int nv, int nz) {
    ContinuousStateWriter writer(path, clock, sample_times_seconds, nq, nv, nz);
    for (std::size_t i = 0; i < clock.sample_count(); ++i) {
        writer.Append(i, continuous_states.col(static_cast<Eigen::Index>(i)));
    }
    writer.Close();
}

nlohmann::json ContinuousStateObservationContract(
    const configuration::SimulationSampleClock& clock) {
    return nlohmann::json{
        {"file", kContinuousStatesFile},
        {"row_join_key", kObservationJoinKey},
        {"time_seconds_role", "audit_only"}, {"state_layout", "[q;v;z]"},
        {"float_precision_digits", std::numeric_limits<double>::max_digits10},
        {"sample_count", clock.sample_count()}, {"start_time_nanoseconds", 0},
        {"terminal_time_nanoseconds", clock.terminal_time_nanoseconds()},
        {"sample_period_nanoseconds", clock.sample_period_nanoseconds()}};
}

std::string SerializeContinuousStateObservationContract(
    const configuration::SimulationSampleClock& clock) {
    return ContinuousStateObservationContract(clock).dump();
}

}  // namespace orvd::vehicle_simulation
