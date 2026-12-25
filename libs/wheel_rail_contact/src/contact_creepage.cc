#include "orvd/wheel_rail_contact/contact_creepage.h"

#include <cmath>

namespace orvd::wheel_rail_contact {

ContactFrame MakeContactFrame(const Eigen::Matrix3d& rotation_track_from_rail,
                              double rail_profile_slope_radians) {
    const double c = std::cos(rail_profile_slope_radians);
    const double s = std::sin(rail_profile_slope_radians);
    ContactFrame frame;
    frame.rotation_track_from_contact.col(0) = rotation_track_from_rail.col(0);
    frame.rotation_track_from_contact.col(1) =
        c * rotation_track_from_rail.col(1) + s * rotation_track_from_rail.col(2);
    frame.rotation_track_from_contact.col(2) =
        c * rotation_track_from_rail.col(2) - s * rotation_track_from_rail.col(1);
    frame.normal_track = frame.rotation_track_from_contact.col(2);
    return frame;
}

Creepages ComputeCreepages(const ContactRelativeMotion& motion,
                           const ContactFrame& frame, double rolling_radius_meters,
                           const CreepageConfiguration& configuration) {
    // Into the contact's own axes. The transpose is the rotation the other way;
    // for an orthonormal frame that is the inverse, exactly.
    const Eigen::Vector3d velocity =
        frame.rotation_track_from_contact.transpose() *
        motion.relative_velocity_track_meters_per_second;
    const Eigen::Vector3d spin = frame.rotation_track_from_contact.transpose() *
                                 motion.relative_spin_track_radians_per_second;

    // The reference averages the carrier station rate and the signed rim speed.
    const double rim_speed =
        -motion.creep_reference_rotation_rate_radians_per_second *
        rolling_radius_meters;
    double reference_speed = 0.5 * (motion.station_rate_meters_per_second + rim_speed);
    const double floor_speed = configuration.minimum_reference_speed_meters_per_second;
    if (std::abs(reference_speed) < floor_speed) {
        // Exactly zero takes the forward sign.
        reference_speed = reference_speed != 0.0
                              ? std::copysign(floor_speed, reference_speed)
                              : floor_speed;
    }

    const double speed = std::abs(reference_speed);
    Creepages creepages;
    creepages.longitudinal = velocity.x() / speed;
    creepages.lateral = velocity.y() / speed;
    creepages.spin_per_meter = spin.z() / speed;
    creepages.reference_speed_meters_per_second = reference_speed;
    return creepages;
}

double ComputeNormalApproachSpeed(const ContactRelativeMotion& motion,
                                  const ContactFrame& frame) {
    // The vertical axis points down and the normal points into the rail, so a
    // wheel descending onto the rail projects positively. No sign flip is
    // needed and adding one would make the damping pull.
    return frame.normal_track.dot(motion.relative_velocity_track_meters_per_second);
}

}  // namespace orvd::wheel_rail_contact
