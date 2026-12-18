#pragma once

#include "orvd/configuration/mechanical_initial_state.h"
#include "orvd/track_geometry/track_geometry.h"

namespace orvd::configuration::internal {

[[nodiscard]] Eigen::Vector3d TrackPositionOf(const FreeBodyStartupState& body);
void SetTrackPosition(FreeBodyStartupState& body, const Eigen::Vector3d& position);

// The contact law currently requires forward travel at start-up.
void RequireForwardContactCarrier(const FreeBodyStartupState& body);

[[nodiscard]] WorldBodyInitialState PlaceBodyOnTrack(
    const FreeBodyInitialPose& pose, const track_geometry::TrackGeometry& line,
    const Eigen::Vector3d& origin_velocity_in_track, const Eigen::Vector3d& angular_velocity_in_body);

// The way back, to the station nearest to the one the record states.
void RecordBodyOnTrack(const WorldBodyInitialState& state,
                       const track_geometry::TrackGeometry& line, FreeBodyStartupState& body);

// The velocities alone, in the track frame at the station the record states.
void RecordBodyMotionOnTrack(const WorldBodyInitialState& state,
                             const track_geometry::TrackGeometry& line,
                             FreeBodyStartupState& body);

}  // namespace orvd::configuration::internal
