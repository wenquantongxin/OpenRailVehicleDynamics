#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

#include <Eigen/Geometry>
#include <cmath>

#include "orvd/wheel_rail_contact/track_irregularity_field.h"

namespace orvd::wheel_rail_contact {

double RailAlignmentSlope(const TrackIrregularityField& field, WheelSide side, double station) {
    return field.LateralSlopeMetersPerMeter(station) +
           (side == WheelSide::kLeft ? 0.5 : -0.5) * field.GaugeSlopeMetersPerMeter(station);
}

PlacedRailSection PlaceRailSectionAtStation(const WheelRailPoseConstants& nominal, WheelSide side,
                                            const TrackIrregularityField* field, double station) {
    using Eigen::AngleAxisd;
    using Eigen::Vector3d;
    Vector3d displacement = Vector3d::Zero();
    Eigen::Matrix3d tangent = Eigen::Matrix3d::Identity();
    double roll = 0.0;
    if (field) {
        const double half_gauge = 0.5 * field->GaugeNarrowingMeters(station);
        displacement.y() = field->LateralDisplacementMeters(station) +
                           (side == WheelSide::kLeft ? half_gauge : -half_gauge);
        displacement.z() = field->VerticalDisplacementMeters(station);
        const double yaw = std::atan(RailAlignmentSlope(*field, side, station));
        const double pitch = -std::atan(field->VerticalSlopeMetersPerMeter(station));
        roll = field->RollRadians(station);
        tangent = (AngleAxisd(yaw, Vector3d::UnitZ()) *
                   AngleAxisd(pitch, Vector3d::UnitY()) *
                   AngleAxisd(roll, Vector3d::UnitX())).toRotationMatrix();
    }
    // Gauge shifts the section and, through its slope, turns it in yaw.
    // Laying cant turns the profile about its own datum, after the
    // excitation has placed it.
    const Vector3d datum(0.0, nominal.rail_lateral_datum_meters,
                        nominal.rail_vertical_datum_meters);
    return {displacement + tangent * datum,
            tangent * AngleAxisd(nominal.rail_roll_radians, Vector3d::UnitX())};
}

ContactPoseScalars BuildContactPoseScalars(
    const Eigen::Vector3d& center_in_rail_meters, const Eigen::Vector3d& axle_in_rail,
    double nominal_rolling_radius_meters) {
    // The wheel marker lies one nominal radius below the axle along
    // the normalised cross product of the rail tangent and the axle.
    const double roll = std::atan2(axle_in_rail.z(), axle_in_rail.y());
    const double yaw = std::atan2(-axle_in_rail.x(),
                                  std::hypot(axle_in_rail.y(), axle_in_rail.z()));
    const double c = std::cos(roll);
    const double s = std::sin(roll);
    const double y = center_in_rail_meters.y();
    const double z = center_in_rail_meters.z();
    return {roll, yaw, c * y + s * z, s * y - c * z - nominal_rolling_radius_meters};
}

}  // namespace orvd::wheel_rail_contact
