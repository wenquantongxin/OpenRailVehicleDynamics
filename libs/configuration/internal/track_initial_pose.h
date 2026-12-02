#pragma once

#include "orvd/configuration/initial_positions.h"
#include "orvd/track_geometry/track_geometry.h"

namespace orvd::configuration {
struct FreeBodyStartupState;
}  // namespace orvd::configuration

namespace orvd::configuration::internal {

[[nodiscard]] Eigen::Vector3d TrackPositionOf(const FreeBodyStartupState& body);
void SetTrackPosition(FreeBodyStartupState& body, const Eigen::Vector3d& position);

struct PlacedTrackBody {
    Eigen::Matrix3d rotation_inertial_from_track;
    FreeBodyInitialPose world_pose;
};

struct TrackBodyAtStation {
    FreeBodyInitialPose local_pose;
    double station_meters;

    [[nodiscard]] PlacedTrackBody PlaceOn(const track_geometry::TrackGeometry& line) const;
};

struct TrackLayoutZero {
    explicit TrackLayoutZero(double station);
    double station_meters;

    [[nodiscard]] TrackBodyAtStation Locate(FreeBodyInitialPose body,
                                            double instance_offset_meters = 0.0) const;
};

}  // namespace orvd::configuration::internal
