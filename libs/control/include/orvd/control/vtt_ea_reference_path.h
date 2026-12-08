#pragma once

#include <array>
#include <memory>
#include <vector>

namespace orvd::control {

// Road and obstacle geometry in metres, in the controller's forward-left plane.
// The lane centre is y=0 and the obstacle rectangle is aligned with the road.
struct VttEaRoadTask {
    double road_min_x, road_max_x, road_min_y, road_max_y;
    double circle_x, circle_y, circle_radius;
    double rectangle_x, rectangle_y, rectangle_length, rectangle_width;
    double clearance, sample_spacing;
};

class VttEaReferencePath {
  public:
    VttEaReferencePath(const VttEaRoadTask& task, double body_length_meters,
                       double body_width_meters, double hinge_distance_meters);

    [[nodiscard]] const std::array<double, 4>& offsets_meters() const { return offsets_; }

    // Three rows (x, y, heading), followed by three rows (vx, vy, heading rate), all
    // in world axes. Targets are lead-body lateral displacement and three heading increments.
    [[nodiscard]] std::vector<std::array<double, 4>> Preview(
        const std::array<double, 18>& planar_state, double hinge_distance_meters, int horizon,
        double period_seconds) const;

  private:
    struct Spline;
    std::array<double, 4> offsets_;
    std::shared_ptr<const Spline> spline_;
};

}  // namespace orvd::control
