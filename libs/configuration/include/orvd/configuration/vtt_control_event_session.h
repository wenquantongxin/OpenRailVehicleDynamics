#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "orvd/configuration/vtt_control_channel_order.h"
#include "orvd/control/vtt_straight_line_controller.h"

namespace orvd::configuration {

struct VttControlBinding {
    std::string observation_frame;
    std::array<std::string, 6> angle_channels;
    std::array<std::string, 12> torque_channels;
};

// The right normal to the directed line in the world XY plane is (-sin ψ, cos ψ).
struct VttReferenceLine {
    double offset_meters{};   // Signed distance along the right normal from the world origin.
    double heading_radians{};
};

struct VttControlObservation {
    double forward_speed_meters_per_second;
    double lateral_error_meters;
    double heading_error_radians;
};

struct VttControlEvent {
    std::uint64_t ordinal;
    double time_seconds;
    VttControlObservation observation;
    control::VttControlCommand command;  // In controller parameter file order.
};

// One transaction per accepted control instant. The assembly outlives the session.
class VttControlEventSession {
 public:
    VttControlEventSession(const AssembledVehicleSystem& assembly, const VttControlBinding& binding,
                           control::VttStraightLineController controller);
    VttControlEventSession(const VttControlEventSession&) = delete;
    VttControlEventSession& operator=(const VttControlEventSession&) = delete;

    [[nodiscard]] double next_event_time_seconds() const noexcept;
    [[nodiscard]] VttControlObservation Observe(system_assembly::SystemRuntimeContext& accepted,
                                                VttReferenceLine line) const;
    [[nodiscard]] VttControlEvent ApplyUpdate(system_assembly::SystemRuntimeContext& accepted,
                                              VttReferenceLine line, double target_speed_meters_per_second);
    // Confirm only after backend construction (U0) or synchronization (subsequent events) succeeds.
    void ConfirmBackendSynchronized();
    void RequireReadyToAdvance() const;

 private:
    enum class Phase { kEventDue, kAwaitingSynchronization, kReadyToAdvance };

    const AssembledVehicleSystem& assembly_;
    multibody_model::FrameHandle frame_;
    internal::VttControlChannelOrder channels_;
    control::VttStraightLineController controller_;
    control::VttStraightLineControllerState memory_{};
    std::uint64_t next_ordinal_{};
    Phase phase_{Phase::kEventDue};
};

}  // namespace orvd::configuration
