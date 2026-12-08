#pragma once

#include <algorithm>
#include <variant>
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
    using configuration_record_comparison::Same;
    if (expected.unpaired_contact.index() != actual.unpaired_contact.index())
        return false;
    if (const auto* declared = std::get_if<configuration::VehicleContactDeclaration>(&expected.unpaired_contact)) {
        if (!Same(*declared, std::get<configuration::VehicleContactDeclaration>(actual.unpaired_contact)))
            return false;
    } else if (const auto* settings = std::get_if<vehicle_project::ProjectContactSettings>(&expected.unpaired_contact)) {
        const auto& read = std::get<vehicle_project::ProjectContactSettings>(actual.unpaired_contact);
        if (!Same(settings->wheel, read.wheel) || !Same(settings->computation, read.computation) ||
            settings->rail_profile_vertical_datum != read.rail_profile_vertical_datum)
            return false;
    }
    const auto& contact = expected.contact_record;
    return Same(expected.vehicle_definition, actual.vehicle_definition) &&
           contact.has_value() == actual.contact_record.has_value() &&
           (!contact ||
            (Same(contact->definition, actual.contact_record->definition) &&
             contact->rail_profile_vertical_datum == actual.contact_record->rail_profile_vertical_datum)) &&
           expected.gravitational_acceleration_meters_per_second_squared ==
               actual.gravitational_acceleration_meters_per_second_squared &&
           expected.simulation == actual.simulation && expected.track == actual.track &&
           expected.initial_state == actual.initial_state && expected.joint_reactions == actual.joint_reactions &&
           SameGroups(expected.element_groups, actual.element_groups) &&
           expected.visual_definition == actual.visual_definition;
}

}  // namespace orvd::vehicle_project_comparison
