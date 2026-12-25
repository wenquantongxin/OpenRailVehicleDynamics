#include "vehicle_project_element_name_spaces.h"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::ElementKind;

// Bodies and frames share the multibody model's frame names, and the vehicle
// force plan refuses one name for two force elements of any of its kinds.
constexpr std::array kBodyAndFrameNameSpace{ElementKind::kRigidBody, ElementKind::kFixedFrame,
                                           ElementKind::kAngleDrivenFrame};
constexpr std::array kJointAndConstraintNameSpace{
    ElementKind::kRevoluteJoint, ElementKind::kBallRpyJoint, ElementKind::kPrismaticJoint,
    ElementKind::kWeldJoint, ElementKind::kFramePairConstraint, ElementKind::kDistanceConstraint,
    ElementKind::kCoordinateCouplingConstraint};
constexpr std::array kContactCarrierNameSpace{ElementKind::kContactCarrier};
constexpr std::array kContactInterfaceNameSpace{ElementKind::kContactInterface};
constexpr std::array kTyreRoadContactNameSpace{ElementKind::kTyreRoadContact};

constexpr std::array kTorqueChannelNameSpace{ElementKind::kActiveTorqueCouple};

constexpr std::array<std::span<const ElementKind>, 8> kNameSpaces{
    kBodyAndFrameNameSpace, kJointAndConstraintNameSpace, kForceElementKinds,
    kContactCarrierNameSpace,
    kContactInterfaceNameSpace, kTyreRoadContactNameSpace, kTorqueChannelNameSpace, kVisualPartKinds};

std::span<const ElementKind> NameSpaceOf(ElementKind kind) {
    for (const std::span<const ElementKind> name_space : kNameSpaces) {
        if (std::ranges::find(name_space, kind) != name_space.end()) {
            return name_space;
        }
    }
    throw std::logic_error("element kind " + std::to_string(std::to_underlying(kind)) +
                           " belongs to no name space");
}

}  // namespace

bool ContainsElementOfKinds(const vehicle_project::VehicleProject& project,
                            std::span<const ElementKind> kinds, const std::string& name) {
    return std::ranges::any_of(kinds, [&project, &name](ElementKind kind) {
        return vehicle_project::ContainsElement(project, {kind, name});
    });
}

std::expected<void, std::string> RequireNameAvailable(
    const vehicle_project::VehicleProject& project, ElementKind kind, const std::string& name) {
    if (const auto error = vehicle_project::ProjectLocalNameError(name))
        return std::unexpected(std::string(*error));
    const std::span<const ElementKind> name_space = NameSpaceOf(kind);
    if (name_space.data() == kBodyAndFrameNameSpace.data()) {
        if (const auto error = configuration::FrameNameError(name))
            return std::unexpected(std::string(*error));
    }
    for (const ElementKind sharing_kind : name_space) {
        if (vehicle_project::ContainsElement(project, {sharing_kind, name})) {
            return std::unexpected("'" + name + "' already names " +
                                   vehicle_project::DescribeElement({sharing_kind, name}));
        }
    }
    return {};
}

}  // namespace orvd::vehicle_project_editing::internal
