#include "orvd/vehicle_project/vehicle_project_invariants.h"

#include <cmath>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project {
namespace {

// The criterion a resolved start-up state applies to its rotations: a few
// rounding steps of the four-term norm, not a repair budget.
constexpr double kUnitQuaternionNormTolerance = 1.0e-12;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("vehicle project." + detail);
}

void CheckCoordinates(const configuration::FreeBodyInitialPose& pose, const std::string& entry) {
    if (!pose.position_meters.allFinite()) {
        Reject(entry + ".position_meters must be finite");
    }
    if (!(std::abs(pose.rotation_reference_from_body.norm() - 1.0) <=
          kUnitQuaternionNormTolerance)) {
        Reject(entry + ".rotation_reference_from_body must be a unit quaternion");
    }
}

void CheckCoordinates(const configuration::RevoluteJointInitialPosition& pose,
                      const std::string& entry) {
    if (!std::isfinite(pose.position_radians)) {
        Reject(entry + ".position_radians must be finite");
    }
}

void CheckCoordinates(const configuration::BallRpyJointInitialPosition& pose,
                      const std::string& entry) {
    if (!pose.roll_pitch_yaw_angles_radians.allFinite()) {
        Reject(entry + ".roll_pitch_yaw_angles_radians must be finite");
    }
}

template <KindWithInitialPosition Kind>
void CheckInitialPositions(const VehicleProject& project) {
    const std::string path = std::string("initial_state.positions.") + Kind::kInitialPositionsKey;
    std::map<std::string, bool> has_initial_record;
    for (const auto& record : *Kind::Records(project)) {
        if (Kind::HasIndependentInitialPosition(record)) {
            has_initial_record.emplace(record.*Kind::kElementName, false);
        }
    }
    for (const auto& pose : project.initial_state.positions.*Kind::kInitialPositions) {
        const std::string& name = pose.*Kind::kInitialName;
        const std::string entry = path + "['" + name + "']";
        const auto found = has_initial_record.find(name);
        if (found == has_initial_record.end()) {
            Reject(entry + " names no " + std::string(Kind::kKindDescription) +
                   " with independent initial coordinates");
        }
        if (found->second) {
            Reject(path + " repeats '" + name + "'");
        }
        found->second = true;
        CheckCoordinates(pose, entry);
    }
    for (const auto& [name, present] : has_initial_record) {
        if (!present) {
            Reject(path + " omits '" + name + "'");
        }
    }
}

// Checks one level of the grouping tree and everything below it. `path`
// locates `groups` in the project. `containing_group_of_element` maps every
// member met so far, by kind and name, to the path of its group.
void RequireGroupInvariants(
    const VehicleProject& project, const std::vector<ElementGroup>& groups, const std::string& path,
    std::map<std::pair<ElementKind, std::string>, std::string>& containing_group_of_element) {
    std::unordered_set<std::string> sibling_names;
    for (std::size_t index = 0; index < groups.size(); ++index) {
        const ElementGroup& group = groups[index];
        if (group.name.empty()) {
            Reject(path + "[" + std::to_string(index) + "].name is empty");
        }
        if (!sibling_names.insert(group.name).second) {
            Reject(path + " repeats the group name '" + group.name + "'");
        }
        const std::string group_path = path + "['" + group.name + "']";
        for (const ElementReference& member : group.members) {
            const std::string element = DescribeElement(member);
            if (!ContainsElement(project, member)) {
                Reject(group_path + ".members names " + element +
                       ", which this project does not contain");
            }
            const auto [containing_group, first_membership] = containing_group_of_element.emplace(
                std::pair(member.kind, member.name), group_path);
            if (!first_membership) {
                Reject(group_path + ".members names " + element + ", which " +
                       containing_group->second +
                       " already contains; an element belongs to at most one group");
            }
        }
        RequireGroupInvariants(project, group.subgroups, group_path + ".subgroups",
                               containing_group_of_element);
    }
}

}  // namespace

void RequireVehicleProjectInvariants(const VehicleProject& project) {
    VisitInitialPositionKinds(
        [&project]<typename Kind>(Kind) { CheckInitialPositions<Kind>(project); });
    std::map<std::pair<ElementKind, std::string>, std::string> containing_group_of_element;
    RequireGroupInvariants(project, project.element_groups, "element_groups",
                           containing_group_of_element);
}

}  // namespace orvd::vehicle_project
