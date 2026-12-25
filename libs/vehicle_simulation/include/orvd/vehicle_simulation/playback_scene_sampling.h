#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/scene_observation/body_state.h"
#include "orvd/scene_observation/scene_frame.h"
#include "orvd/scene_observation/wheel_spin_sampling.h"

namespace orvd::vehicle_simulation {

struct PlaybackFrameSample {
    std::uint64_t time_nanoseconds;
    std::size_t column;
};

// Each state column belongs to one or both clocks.
struct PlaybackSamplingTimes {
    std::vector<double> times_seconds;
    std::vector<std::size_t> output_columns;
    std::vector<PlaybackFrameSample> frames;
};

// The validated frame period is positive. A final frame lands at the terminal
// time even when the frame period does not divide the run duration.
[[nodiscard]] PlaybackSamplingTimes MakePlaybackSamplingTimes(
    const configuration::SimulationSampleClock& output_clock,
    std::int64_t frame_period_nanoseconds);

class PlaybackSceneSampler {
   public:
    // Without dense intermediate samples every frame after the first is the end of an advance.
    // With them the last frame is, unless the run stopped between two frames.
    PlaybackSceneSampler(const multibody_model::MultibodyModel& model,
                         const scene_observation::SceneTopology& topology,
                         bool dense_intermediate_samples = true,
                         bool ends_at_accepted_endpoint = true);

    [[nodiscard]] bool has_wheel_spin_angles() const noexcept {
        return wheel_spin_sampler_.available();
    }
    [[nodiscard]] scene_observation::SceneFrame Sample(
        const multibody_model::MultibodyEvaluationContext& context,
        std::size_t index, std::size_t frame_count, double time_seconds,
        std::uint64_t time_nanoseconds) const;

   private:
    bool dense_intermediate_samples_;
    bool ends_at_accepted_endpoint_;
    scene_observation::BodyStateSampler body_sampler_;
    scene_observation::WheelSpinAngleSampler wheel_spin_sampler_;
};

}  // namespace orvd::vehicle_simulation
