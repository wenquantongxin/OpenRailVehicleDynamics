#pragma once

#include <algorithm>
#include <vector>

#include "configuration_record_comparison.h"
#include "orvd/vehicle_project/vehicle_project.h"

// Part-by-part comparison of two vehicle projects: the configuration records
// member by member (configuration_record_comparison.h), and the gravity, the
// initial state, grouping tree and typed visual definition.

namespace orvd::vehicle_project_comparison {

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
    const auto& [vehicle_definition, contact_record, gravitational_acceleration, track,
                 initial_state, simulation, element_groups, visual_definition] = expected;
    return configuration_record_comparison::Same(vehicle_definition, actual.vehicle_definition) &&
           contact_record.has_value() == actual.contact_record.has_value() &&
           (!contact_record.has_value() ||
            (configuration_record_comparison::Same(contact_record->definition,
                                                   actual.contact_record->definition) &&
             contact_record->rail_profile_vertical_datum ==
                 actual.contact_record->rail_profile_vertical_datum)) &&
           gravitational_acceleration ==
               actual.gravitational_acceleration_meters_per_second_squared &&
           simulation == actual.simulation && track == actual.track && initial_state == actual.initial_state &&
           SameGroups(element_groups, actual.element_groups) &&
           visual_definition == actual.visual_definition;
}

}  // namespace orvd::vehicle_project_comparison
