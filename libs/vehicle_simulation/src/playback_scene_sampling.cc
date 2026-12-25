#include "orvd/vehicle_simulation/playback_scene_sampling.h"

#include <algorithm>

namespace orvd::vehicle_simulation {

PlaybackSamplingTimes MakePlaybackSamplingTimes(
    const configuration::SimulationSampleClock& output_clock,
    std::int64_t frame_period_nanoseconds) {
    PlaybackSamplingTimes samples;
    const auto frame_period = static_cast<std::uint64_t>(frame_period_nanoseconds);
    const auto terminal = output_clock.terminal_time_nanoseconds();
    std::uint64_t frame_time = 0;
    std::size_t output_index = 0;
    while (output_index < output_clock.sample_count()) {
        const auto output_time = output_clock.TargetTimeNanoseconds(output_index);
        const auto tick = std::min(frame_time, output_time);
        const auto column = samples.times_seconds.size();
        if (tick == output_time) {
            // Use the table clock's exact binary64 time at every shared tick,
            // including the terminal frame.
            samples.times_seconds.push_back(output_clock.TargetTimeSeconds(output_index));
            samples.output_columns.push_back(column);
            ++output_index;
        } else {
            samples.times_seconds.push_back(static_cast<double>(tick) * 1.0e-9);
        }
        if (tick == frame_time) {
            samples.frames.push_back({tick, column});
            frame_time += std::min(frame_period, terminal - frame_time);
        }
    }
    return samples;
}

PlaybackSceneSampler::PlaybackSceneSampler(
    const multibody_model::MultibodyModel& model,
    const scene_observation::SceneTopology& topology, bool dense_intermediate_samples,
    bool ends_at_accepted_endpoint)
    : dense_intermediate_samples_(dense_intermediate_samples),
      ends_at_accepted_endpoint_(ends_at_accepted_endpoint),
      body_sampler_(model), wheel_spin_sampler_(model, topology) {}

scene_observation::SceneFrame PlaybackSceneSampler::Sample(
    const multibody_model::MultibodyEvaluationContext& context,
    std::size_t index, std::size_t frame_count, double time_seconds,
    std::uint64_t time_nanoseconds) const {
    using scene_observation::SamplePhase;
    scene_observation::SceneFrame frame;
    frame.identity.time_seconds = time_seconds;
    frame.identity.time_nanoseconds = static_cast<std::int64_t>(time_nanoseconds);
    frame.identity.sample_index = static_cast<std::int64_t>(index);
    if (index == 0) {
        frame.identity.phase = SamplePhase::kInitialAcceptedState;
    } else if (!dense_intermediate_samples_ ||
               (ends_at_accepted_endpoint_ && index + 1 == frame_count)) {
        frame.identity.phase = SamplePhase::kAcceptedEndpoint;
    } else {
        frame.identity.phase = SamplePhase::kDenseIntermediateSample;
    }
    frame.bodies = body_sampler_.Sample(context);
    if (has_wheel_spin_angles()) {
        frame.wheel_spin_angles_radians.resize(wheel_spin_sampler_.wheel_count());
        wheel_spin_sampler_.Sample(context, frame.wheel_spin_angles_radians);
    }
    return frame;
}

}  // namespace orvd::vehicle_simulation
