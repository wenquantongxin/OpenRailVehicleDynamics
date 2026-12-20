#pragma once

#include <Eigen/Core>

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"

namespace orvd::wheel_rail_contact {

// At the profile coordinate the wheel and rail profile markers share a
// transverse plane normal to the local rail tangent. The track-station
// convention uses the station inferred from the carrier alone.
enum class RailProfileOriginMode {
    kTrackStation,
    kProfileCoordinate,
};

// Nominal dimensions of one wheel and its rail.
struct WheelRailPoseConstants {
    // Where the rail profile's origin sits across and along the track's
    // vertical, and how the rail is rolled. The first and third come from the
    // gauge datum; the second is the resolved vertical offset the start-up
    // state carries.
    double rail_lateral_datum_meters{0.0};
    double rail_vertical_datum_meters{0.0};
    double rail_roll_radians{0.0};
    // The wheel profile's datum on the wheelset: how far out along the axle,
    // signed for the side, and how far down from the axle centre.
    double wheel_lateral_datum_meters{0.0};
    double nominal_rolling_radius_meters{0.0};
};

class TrackIrregularityField;

// A rail section at its effective station. The same spatial placement is used for contact and
// drawing.
struct PlacedRailSection {
    Eigen::Vector3d offset_track_meters;
    Eigen::Matrix3d rotation_track_from_profile;
    [[nodiscard]] const Eigen::Vector3d& OffsetInTrack() const { return offset_track_meters; }
    [[nodiscard]] Eigen::Matrix3d RotationIn(const Eigen::Matrix3d& reference_from_track) const {
        return reference_from_track * rotation_track_from_profile;
    }
};

[[nodiscard]] double RailAlignmentSlope(const TrackIrregularityField& field, WheelSide side,
                                        double station);
[[nodiscard]] PlacedRailSection PlaceRailSectionAtStation(const WheelRailPoseConstants& nominal,
                                                          WheelSide side,
                                                          const TrackIrregularityField* field,
                                                          double station);

// The four numbers the contact geometry solves against.
struct ContactPoseScalars {
    double roll_radians{0.0};
    double yaw_radians{0.0};
    double lateral_offset_meters{0.0};
    // Positive upward: how far the wheel datum is raised above the rail datum.
    double vertical_raise_meters{0.0};
};

// The centre of the nominal rolling circle and the unit axle direction
// are both expressed in the placed rail profile frame. The transverse
// offset in this plane is RE78 y / cos(yaw).
[[nodiscard]] ContactPoseScalars BuildContactPoseScalars(
    const Eigen::Vector3d& center_in_rail_meters, const Eigen::Vector3d& axle_in_rail,
    double nominal_rolling_radius_meters);

}  // namespace orvd::wheel_rail_contact
