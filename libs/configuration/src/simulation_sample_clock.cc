#include "orvd/configuration/simulation_sample_clock.h"

#include <limits>
#include <stdexcept>

namespace orvd::configuration {

SimulationSampleClock::SimulationSampleClock(std::int64_t terminal_time_nanoseconds,
                                             std::int64_t sample_period_nanoseconds)
    : terminal_time_nanoseconds_(terminal_time_nanoseconds),
      sample_period_nanoseconds_(sample_period_nanoseconds) {
    if (terminal_time_nanoseconds <= 0) {
        throw SampleClockError(SampleClockError::Input::kTerminalTime,
                               "simulation sample clock: terminal time must be positive");
    }
    if (sample_period_nanoseconds <= 0) {
        throw SampleClockError(SampleClockError::Input::kSamplePeriod,
                               "simulation sample clock: sample period must be positive");
    }
    if (terminal_time_nanoseconds_ % sample_period_nanoseconds_ != 0) {
        throw SampleClockError(SampleClockError::Input::kTerminalTime,
                               "simulation sample clock: terminal time must be an integer "
                               "multiple of the sample period");
    }

    const std::uint64_t base_terminal_index =
        terminal_time_nanoseconds_ / sample_period_nanoseconds_;
    if (base_terminal_index >=
        static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        throw SampleClockError(SampleClockError::Input::kSamplePeriod,
                               "simulation sample clock: sample count does not fit in "
                               "memory indexing");
    }
    sample_count_ = static_cast<std::size_t>(base_terminal_index) + 1U;

    constexpr double kSecondsPerNanosecond = 1.0e-9;
    sample_period_seconds_ =
        static_cast<double>(sample_period_nanoseconds_) * kSecondsPerNanosecond;
    terminal_time_seconds_ = static_cast<double>(base_terminal_index) * sample_period_seconds_;
}

double SimulationSampleClock::TargetTimeSeconds(std::uint64_t index) const {
    if (index >= sample_count_) {
        throw std::out_of_range(
            "simulation sample clock: sample index exceeds the terminal "
            "index");
    }
    return static_cast<double>(index) * sample_period_seconds_;
}

std::uint64_t SimulationSampleClock::TargetTimeNanoseconds(std::uint64_t index) const {
    if (index >= sample_count_) {
        throw std::out_of_range(
            "simulation sample clock: sample index exceeds the terminal "
            "index");
    }
    return index * sample_period_nanoseconds_;
}

std::vector<double> SimulationSampleClock::MakeSampleTimesSeconds() const {
    std::vector<double> result(sample_count_);
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = TargetTimeSeconds(static_cast<std::uint64_t>(index));
        if (index != 0 && !(result[index] > result[index - 1])) {
            throw std::invalid_argument(
                "simulation sample clock: the configured integer clock "
                "does not map to strictly increasing binary64 times");
        }
    }
    return result;
}

}  // namespace orvd::configuration
