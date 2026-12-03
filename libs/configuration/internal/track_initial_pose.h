#pragma once

#include "orvd/configuration/mechanical_initial_state.h"
#include "orvd/track_geometry/track_geometry.h"

namespace orvd::configuration::internal {

[[nodiscard]] Eigen::Vector3d TrackPositionOf(const FreeBodyStartupState& body);
void SetTrackPosition(FreeBodyStartupState& body, const Eigen::Vector3d& position);

struct TrackBodyAtStation {
    FreeBodyInitialPose local_pose;
    double station_meters;

    [[nodiscard]] WorldBodyInitialState PlaceOn(
        const track_geometry::TrackGeometry& line, const Eigen::Vector3d& origin_velocity_in_track,
        const Eigen::Vector3d& angular_velocity_in_body) const;
};

struct TrackLayoutZero {
    explicit TrackLayoutZero(double station);
    double station_meters;

    [[nodiscard]] TrackBodyAtStation Locate(FreeBodyInitialPose body,
                                            double instance_offset_meters = 0.0) const;
};

}  // namespace orvd::configuration::internal
