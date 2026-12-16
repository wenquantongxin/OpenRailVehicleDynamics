#include "orvd/vehicle_project/vehicle_project_invariants.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "project_assembly_declarations.h"
#include "record_validation_error.h"
#include "vehicle_project_initial_state_fields.h"

namespace orvd::vehicle_project {
namespace {

// The criterion a resolved start-up state applies to its rotations: a few
// rounding steps of the four-term norm, not a repair budget.
constexpr double kUnitQuaternionNormTolerance = 1.0e-12;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("vehicle project." + detail);
}

void CheckInitialValue(double value, const std::string& path) {
    if (!std::isfinite(value)) {
        Reject(path + " must be finite");
    }
}
void CheckInitialValue(const Eigen::Vector3d& value, const std::string& path) {
    if (!value.allFinite()) {
        Reject(path + " must be finite");
    }
}
void CheckInitialValue(const std::array<bool, 3>&, const std::string&) {}
void CheckInitialValue(const Eigen::Quaterniond& value, const std::string& path) {
    if (!(std::abs(value.norm() - 1.0) <= kUnitQuaternionNormTolerance)) {
        Reject(path + " must be a unit quaternion");
    }
}

template <KindWithInitialRecord Kind>
void CheckInitialRecords(const auto& model, const ProjectInitialState& state,
                         const std::string& instance_path) {
    const std::string path = std::string("initial_state.") + Kind::kInitialRecordsKey;
    const auto reject = [&](const std::string& name, const std::string& detail) {
        throw configuration::internal::RecordValidationError(
            typeid(typename Kind::Record), name, "vehicle project." + detail, path);
    };
    std::map<std::string, bool> has_initial_record;
    if (const auto* records = Kind::Records(model)) {
        for (const auto& record : *records) {
            if (Kind::HasInitialRecord(record)) {
                has_initial_record.emplace(SubsystemObjectAddress(instance_path, record.*Kind::kElementName),
                                           false);
            }
        }
    }
    for (const auto& initial : state.*Kind::kInitialRecords) {
        const std::string& name = initial.*Kind::kInitialName;
        const std::string entry = path + "['" + name + "']";
        const auto found = has_initial_record.find(name);
        if (found == has_initial_record.end()) {
            reject(name, entry + " names no " + std::string(Kind::kKindDescription) +
                   " with an independent initial record");
        }
        if (found->second) {
            reject(name, path + " repeats '" + name + "'");
        }
        found->second = true;
        const auto check = [&](auto field) {
            if constexpr (!std::same_as<std::remove_cvref_t<decltype(initial.*field.member)>,
                                        std::string>) {
                configuration::internal::WithRecordLocation(
                    typeid(initial), name,
                    [&] { CheckInitialValue(initial.*field.member, entry + "." + field.key); },
                    field.key);
            }
        };
        std::apply([&](auto... field) { (check(field), ...); },
                   internal::InitialFields(std::type_identity<typename Kind::InitialRecord>{}));
    }
    for (const auto& [name, present] : has_initial_record) {
        if (!present) {
            reject(name, path + " omits '" + name + "'");
        }
    }
}

// Checks one level of the grouping tree and everything below it. `path`
// locates `groups` in the project. `containing_group_of_element` maps every
// member met so far, by kind and name, to the path of its group.
void RequireGroupInvariants(
    const auto& model, const std::vector<ElementGroup>& groups, const std::string& path,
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
            if (!ContainsElement(model, member)) {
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
        RequireGroupInvariants(model, group.subgroups, group_path + ".subgroups",
                               containing_group_of_element);
    }
}

void RequireInitialRecords(const auto& model, const ProjectInitialState& state,
                           const std::string& instance_path) {
    VisitInitialRecordKinds([&]<typename Kind>(Kind) {
        CheckInitialRecords<Kind>(model, state, instance_path);
    });
}

void RequireModelGroups(const auto& model, const std::string& instance_path) {
    std::map<std::pair<ElementKind, std::string>, std::string> containing_group_of_element;
    RequireGroupInvariants(model, model.element_groups,
                           SubsystemObjectAddress(instance_path, "element_groups"),
                           containing_group_of_element);
}

}  // namespace

void RequireInitialStateInvariants(const VehicleProject& project) {
    if (const auto* datum = RootRailDatum(project)) {
        CheckInitialValue(datum->offset_meters,
                          "initial_state.rail_profile_vertical_datum.offset_meters");
        if (project.track) {
            configuration::internal::WithRecordLocation(
                typeid(*datum), {},
                [&] {
                    project.track->cross_section.RequireDatumProfile(datum->rail_profile_identifier);
                },
                "rail_profile_identifier");
        }
    }
    RequireInitialRecords(project, project.initial_state, {});
}

void RequireVehicleProjectInvariants(const VehicleProject& project) {
    RequireInitialStateInvariants(project);
    RequireModelGroups(project, {});
}

void internal::RequireSubsystemInvariants(const SubsystemDefinition& model,
                                          const std::string& instance_path,
                                          const ProjectInitialState& resolved_state) {
    RequireInitialRecords(model, resolved_state, instance_path);
    RequireModelGroups(model, instance_path);
}

}  // namespace orvd::vehicle_project
