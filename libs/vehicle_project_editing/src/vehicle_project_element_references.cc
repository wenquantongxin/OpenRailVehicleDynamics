#include "vehicle_project_element_references.h"

#include <algorithm>
#include <optional>
#include <span>
#include <variant>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "vehicle_project_element_name_spaces.h"
#include "vehicle_project_element_property_tables.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::ElementKind;
using vehicle_project::ElementReference;

template <typename Member>
constexpr bool kIsReferenceMember = false;

template <typename Record, typename Name>
constexpr bool kIsReferenceMember<ReferenceMember<Record, Name>> = true;

// Visit occupied reference fields in declaration order. Optional references
// participate when set, just like required ones.
template <vehicle_project::ProjectOrSubsystem Model, typename Visitor>
void ForEachReference(Model& model, Visitor&& visit) {
    for (const ElementKind kind : vehicle_project::kElementKinds) {
        vehicle_project::VisitElementKind(kind, [&]<typename KindRecords>(KindRecords) {
            using Record = typename KindRecords::Record;
            auto* const records = KindRecords::Records(model);
            if (!records)
                return;
            for (auto& record : *records) {
                const ElementReference holder{kind, record.*KindRecords::kElementName};
                for (const RecordProperty<Record>& property : kRecordProperties<Record>) {
                    std::visit([&]<typename Member>(const Member& member) {
                        if constexpr (kIsReferenceMember<Member>) {
                            auto& name = record.*member.member;
                            if constexpr (std::is_same_v<std::remove_cvref_t<decltype(name)>, std::string>)
                                visit(holder, name, member);
                            else if (name)
                                visit(holder, *name, member);
                        }
                    }, property.member);
                }
            }
        });
    }
}

// Only the object's own model and its ancestors can refer to it. Each field
// sees the target address relative to the model declaring that field.
template <typename Project, typename Visitor>
void VisitReferencesTo(Project& project, const std::string& address, std::optional<ElementKind> kind,
                       Visitor&& visit) {
    const auto in_model = [&](auto& model, const std::string& owner, const std::string& target) {
        const auto prefix = target + "/";
        ForEachReference(model, [&](const ElementReference& holder, auto& name, const auto& field) {
            if ((!kind || target.contains('/')) && !field.ReferencesSubsystems())
                return;
            if (kind ? (name == target && std::ranges::contains(field.referenced_kinds, *kind))
                     : name.starts_with(prefix)) {
                visit(ElementReference{holder.kind, vehicle_project::SubsystemObjectAddress(owner, holder.name)},
                      name, target, field.referenced_kinds);
            }
        });
    };
    in_model(project, {}, address);
    for (auto end = address.find('/'); end != address.npos; end = address.find('/', end + 1)) {
        const auto owner = address.substr(0, end);
        in_model(vehicle_project::SubsystemInstanceAt(project.subsystems, owner).model, owner,
                 address.substr(end + 1));
    }
}

void Redirect(vehicle_project::VehicleProject& project, const std::string& address,
              std::optional<ElementKind> kind, const std::string& new_address) {
    UpdateJointReactionReferences(project, address, kind, &new_address);
    VisitReferencesTo(project, address, kind, [&](const auto&, std::string& name,
                                                  const std::string& target, auto) {
        // Keep the reference relative to its holder and preserve any suffix inside an instance.
        name.replace(0, target.size(), new_address.substr(address.size() - target.size()));
    });
}

std::vector<ElementReference> CollectReferences(const vehicle_project::VehicleProject& project,
                                                const std::string& address,
                                                std::optional<ElementKind> kind,
                                                std::optional<ElementKind> replacement = {}) {
    std::vector<ElementReference> result;
    VisitReferencesTo(project, address, kind, [&](const ElementReference& holder, const auto&, const auto&,
                                                  std::span<const ElementKind> allowed) {
        if (replacement && std::ranges::contains(allowed, *replacement))
            return;
        if (result.empty() || result.back() != holder)
            result.push_back(holder);
    });
    return result;
}

}  // namespace

void UpdateJointReactionReferences(vehicle_project::VehicleProject& project, const std::string& address,
                                   std::optional<ElementKind> kind, const std::string* replacement) {
    if (kind && !std::ranges::contains(kJointKinds, *kind))
        return;
    const auto matches = [&](const std::string& joint) {
        return kind ? joint == address : joint.starts_with(address + "/");
    };
    if (replacement) {
        for (auto& joint : project.joint_reactions)
            if (matches(joint))
                joint.replace(0, address.size(), *replacement);
    } else {
        std::erase_if(project.joint_reactions, matches);
    }
}

void RedirectSubsystemReferences(vehicle_project::VehicleProject& project, const std::string& instance,
                                 const std::string& new_address) {
    Redirect(project, instance, {}, new_address);
}

std::vector<ElementReference> CollectSubsystemDependents(
    const vehicle_project::VehicleProject& project, const std::string& instance) {
    return CollectReferences(project, instance, {});
}

std::vector<ElementReference> CollectReferringElements(
    const vehicle_project::VehicleProject& project, const ElementReference& target) {
    return CollectReferences(project, target.name, target.kind);
}

std::vector<ElementReference> CollectReferringElementsUnableToName(
    const vehicle_project::VehicleProject& project, const ElementReference& target,
    ElementKind kind) {
    return CollectReferences(project, target.name, target.kind, kind);
}

void RedirectReferences(vehicle_project::VehicleProject& project, const ElementReference& target,
                        const std::string& new_address) {
    Redirect(project, target.name, target.kind, new_address);
}

}  // namespace orvd::vehicle_project_editing::internal
