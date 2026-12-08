#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "orvd/actuation/vtt_wheel_actuator.h"
#include "orvd/configuration/vtt_control_channel_order.h"
#include "orvd/control/vtt_ea_mpc.h"

namespace orvd::configuration {

struct VttEaMpcBinding {
    std::array<std::string, 3> observation_frames;
    std::array<std::string, 12> tyres;
    std::array<std::string, 6> angle_channels;
    std::array<std::string, 12> torque_channels;
};

// Samples and commands at the session boundary use the EA forward/left/up axes.
struct VttEaSample {
    control::VttEaObservation observation;
    std::array<double, 12> normal_forces_newtons;
};

struct VttEaControlEvent {
    std::uint64_t ordinal;
    double time_seconds;
    bool decision;
    VttEaSample sample;
    control::VttControlCommand target, applied;
    double decision_seconds;  // Elapsed time in the controller, zero on actuator-only events.
};

// Advance on one 5 ms clock. Even events select the next 10 ms target.
class VttEaMpcEventSession {
 public:
    VttEaMpcEventSession(const AssembledVehicleSystem& assembly, const VttEaMpcBinding& binding,
                         control::VttEaMpcController controller, actuation::VttWheelActuatorLimits limits);
    VttEaMpcEventSession(const VttEaMpcEventSession&) = delete;
    VttEaMpcEventSession& operator=(const VttEaMpcEventSession&) = delete;

    [[nodiscard]] double next_event_time_seconds() const noexcept;
    [[nodiscard]] VttEaSample Observe(system_assembly::SystemRuntimeContext& accepted) const;
    [[nodiscard]] VttEaControlEvent ApplyUpdate(system_assembly::SystemRuntimeContext& accepted,
                                                const control::VttEaReferencePath& path,
                                                double target_speed_meters_per_second);
    // Confirm only after backend construction (U0) or synchronization succeeds.
    void ConfirmBackendSynchronized();
    void RequireReadyToAdvance() const;

 private:
    enum class Phase { kEventDue, kAwaitingSynchronization, kReadyToAdvance };

    const AssembledVehicleSystem& assembly_;
    internal::VttControlChannelOrder channels_;
    std::array<multibody_model::FrameHandle, 3> frames_;
    std::array<int, 12> tyre_indices_;
    control::VttEaMpcController controller_;
    actuation::VttWheelActuatorLimits limits_;
    control::VttEaMpcState memory_;
    control::VttControlCommand target_;
    std::array<double, 3> headings_{};
    std::uint64_t next_ordinal_{};
    Phase phase_{Phase::kEventDue};
};

}  // namespace orvd::configuration
