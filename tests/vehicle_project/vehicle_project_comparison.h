#pragma once

#include <algorithm>
#include <vector>

#include "configuration_record_comparison.h"
#include "orvd/vehicle_project/vehicle_project.h"

// Part-by-part comparison of two vehicle projects: the configuration records
// member by member (configuration_record_comparison.h), and the gravity, the
// initial positions, grouping tree and typed visual definition. A structured binding names every
// member of each type it compares, so a member added to one stops the tests
// using it compiling until it is compared too.

namespace orvd::vehicle_project_comparison {

inline bool SameInitialPose(const configuration::FreeBodyInitialPose& a,
                            const configuration::FreeBodyInitialPose& b) {
    const auto& [name, position, rotation] = a;
    return name == b.body_name && position == b.position_meters &&
           rotation.coeffs() == b.rotation_reference_from_body.coeffs();
}

inline bool SameInitialState(const vehicle_project::ProjectInitialState& expected,
                             const vehicle_project::ProjectInitialState& actual) {
    const auto& [frame, positions] = expected;
    const auto& [bodies, revolute, ball] = positions;
    return frame == actual.reference_frame &&
           std::ranges::equal(bodies, actual.positions.free_bodies, SameInitialPose) &&
           std::ranges::equal(revolute, actual.positions.revolute_joints,
                              [](const auto& left, const auto& right) {
                                  const auto& [name, angle] = left;
                                  return name == right.joint_name &&
                                         angle == right.position_radians;
                              }) &&
           std::ranges::equal(
               ball, actual.positions.ball_rpy_joints, [](const auto& left, const auto& right) {
                   const auto& [name, angles] = left;
                   return name == right.joint_name && angles == right.roll_pitch_yaw_angles_radians;
               });
}

inline bool SameGroups(const std::vector<vehicle_project::ElementGroup>& expected,
                       const std::vector<vehicle_project::ElementGroup>& actual) {
    return std::ranges::equal(
        expected, actual,
        [](const vehicle_project::ElementGroup& left, const vehicle_project::ElementGroup& right) {
            const auto& [name, members, subgroups] = left;
            return name == right.name && members == right.members &&
                   SameGroups(subgroups, right.subgroups);
        });
}

inline bool SameProject(const vehicle_project::VehicleProject& expected,
                        const vehicle_project::VehicleProject& actual) {
    const auto& [vehicle_definition, contact_record, gravitational_acceleration, initial_state,
                 element_groups, visual_definition] = expected;
    return configuration_record_comparison::Same(vehicle_definition, actual.vehicle_definition) &&
           contact_record.has_value() == actual.contact_record.has_value() &&
           (!contact_record.has_value() ||
            configuration_record_comparison::Same(*contact_record, *actual.contact_record)) &&
           gravitational_acceleration ==
               actual.gravitational_acceleration_meters_per_second_squared &&
           SameInitialState(initial_state, actual.initial_state) &&
           SameGroups(element_groups, actual.element_groups) &&
           visual_definition == actual.visual_definition;
}

}  // namespace orvd::vehicle_project_comparison
