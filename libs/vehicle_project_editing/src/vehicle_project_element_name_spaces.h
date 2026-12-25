#pragma once

#include <algorithm>
#include <array>
#include <expected>
#include <span>
#include <string>

#include "orvd/vehicle_project/vehicle_project.h"

// The name spaces elements are named in, as the kernel has them: rigid bodies
// and fixed frames share one, since a frame is named by either. Joint kinds share
// one with the constraints, whose forces are listed with theirs; mechanical force
// element kinds share one, and contact carriers,
// contact interfaces and tyre contacts each have their own. Within a name space a name
// identifies one element, so a reference, which names kinds of one name space,
// identifies the element it names. Kinds of different name spaces may share a name.

namespace orvd::vehicle_project_editing::internal {

// The joint kinds and the force element kinds, in ElementKind's order: each
// group one name space, and one list in the model tree.
inline constexpr std::array kJointKinds{vehicle_project::ElementKind::kRevoluteJoint,
                                        vehicle_project::ElementKind::kBallRpyJoint,
                                        vehicle_project::ElementKind::kPrismaticJoint,
                                        vehicle_project::ElementKind::kWeldJoint};
inline constexpr std::array kConstraintKinds{
    vehicle_project::ElementKind::kFramePairConstraint,
    vehicle_project::ElementKind::kDistanceConstraint,
    vehicle_project::ElementKind::kCoordinateCouplingConstraint};
inline constexpr std::array kForceElementKinds{
    vehicle_project::ElementKind::kTranslationalSpringDamper,
    vehicle_project::ElementKind::kRollSpringDamperCouple,
    vehicle_project::ElementKind::kSeriesSpringViscousDamper,
    vehicle_project::ElementKind::kPointToPointSeriesSpringBilinearDamper,
    vehicle_project::ElementKind::kSaturatedPiecewiseLinearDamper,
    vehicle_project::ElementKind::kReferenceFrameLinearBushing,
    vehicle_project::ElementKind::kPointToPointLinearSpringDamper,
    vehicle_project::ElementKind::kPointToPointHystereticSpring,
};

inline constexpr std::array kVisualPartKinds{
    vehicle_project::ElementKind::kVisualBox, vehicle_project::ElementKind::kVisualCylinder,
    vehicle_project::ElementKind::kVisualSphere, vehicle_project::ElementKind::kVisualAxes};

inline bool IsVisualPart(vehicle_project::ElementKind kind) {
    return std::ranges::find(kVisualPartKinds, kind) != kVisualPartKinds.end();
}

// Whether the project holds an element of one of `kinds` named `name`.
[[nodiscard]] bool ContainsElementOfKinds(const vehicle_project::VehicleProject& project,
                                          std::span<const vehicle_project::ElementKind> kinds,
                                          const std::string& name);

// Refuses `name` for a new or renamed element of `kind`: an empty name, a name
// an element of the same name space holds, and the world's own name among
// rigid bodies and fixed frames.
[[nodiscard]] std::expected<void, std::string> RequireNameAvailable(
    const vehicle_project::VehicleProject& project, vehicle_project::ElementKind kind,
    const std::string& name);

}  // namespace orvd::vehicle_project_editing::internal
