#pragma once

#include <vector>

#include "orvd/wheel_rail_contact/profile_points.h"

namespace orvd::wheel_rail_contact {

struct WheelProfilePreprocessingConfiguration {
    // A positive step sets the target spacing along the profile. Zero preserves
    // the authored nodes.
    double equal_arc_length_rescan_step_meters{0.0};
};

struct WheelProfileControlNodes {
    std::vector<double> lateral_meters;
    std::vector<double> vertical_meters;
    std::vector<double> height_slope;  // dz/dy in the side-resolved profile.
    // Length estimate used to choose the segment count. Zero without a rescan.
    double total_arc_length_meters{0.0};
};

// Rescan both coordinates at equal intervals of the cumulative chord length
// of the authored profile. Mirror the result for the left side, including
// the sign of the slope.
class WheelProfilePreprocessing {
   public:
    // Throws std::invalid_argument when the step is not finite or is negative.
    explicit WheelProfilePreprocessing(WheelProfilePreprocessingConfiguration configuration);

    [[nodiscard]] double step_meters() const { return step_meters_; }

    // Each requires a profile of the corresponding role.
    [[nodiscard]] WheelProfileControlNodes LayControlNodes(const ProfilePoints& authored,
                                                           WheelSide side) const;
    [[nodiscard]] WheelProfileControlNodes LayRailControlNodes(const ProfilePoints& authored,
                                                               WheelSide side) const;

   private:
    double step_meters_{0.0};
};

}  // namespace orvd::wheel_rail_contact
