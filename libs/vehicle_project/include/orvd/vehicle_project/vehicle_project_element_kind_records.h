#pragma once

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include "orvd/configuration/point_to_point_spring_definitions.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"

// What each element kind is and where a project keeps its records.
//
// For every ElementKind, ElementKindRecords<kind> states the record type that
// declares an element of that kind, the record member holding the element's
// name, how a diagnostic names the kind, the word a project file and the
// modelling service write the kind as, and the project's container of those
// records. VisitElementKind turns a kind known only at run time into that
// compile-time statement; it needs no project, so it serves questions about a
// kind as well as questions about a project's elements. FindElementRecord and
// ContainsElement look one element up by its name, DescribeElementKind and
// DescribeElement name a kind and an element in diagnostics, and
// ElementKindWord and FindElementKindWrittenAs turn a kind into its word and
// back.

namespace orvd::vehicle_project {

// Every element kind, in the order ElementKind declares them, which is the
// order an outline lists elements in, kind by kind.
inline constexpr std::array kElementKinds{
    ElementKind::kRigidBody,
    ElementKind::kFixedFrame,
    ElementKind::kAngleDrivenFrame,
    ElementKind::kRevoluteJoint,
    ElementKind::kBallRpyJoint,
    ElementKind::kPrismaticJoint,
    ElementKind::kWeldJoint,
    ElementKind::kTranslationalSpringDamper,
    ElementKind::kRollSpringDamperCouple,
    ElementKind::kSeriesSpringViscousDamper,
    ElementKind::kPointToPointSeriesSpringBilinearDamper,
    ElementKind::kSaturatedPiecewiseLinearDamper,
    ElementKind::kReferenceFrameLinearBushing,
    ElementKind::kPointToPointLinearSpringDamper,
    ElementKind::kPointToPointHystereticSpring,
    ElementKind::kFramePairConstraint,
    ElementKind::kDistanceConstraint,
    ElementKind::kCoordinateCouplingConstraint,
    ElementKind::kContactCarrier,
    ElementKind::kContactInterface,
    ElementKind::kTyreRoadContact,
    ElementKind::kActiveTorqueCouple,
    ElementKind::kVisualBox,
    ElementKind::kVisualCylinder,
    ElementKind::kVisualSphere,
    ElementKind::kVisualAxes,
};
static_assert(
    [] {
        for (std::size_t index = 0; index < kElementKinds.size(); ++index) {
            if (static_cast<std::size_t>(std::to_underlying(kElementKinds[index])) != index) {
                return false;
            }
        }
        return true;
    }(),
    "kElementKinds lists the element kinds in declaration order, each once");

// A vehicle project seen as const or as mutable. Records reached through it
// share its constness.
template <typename Project>
concept ConstOrMutableVehicleProject = std::same_as<std::remove_const_t<Project>, VehicleProject>;

template <typename Model>
concept ConstOrMutableSubsystem = std::same_as<std::remove_const_t<Model>, SubsystemDefinition>;

template <typename Model>
concept ProjectOrSubsystem = ConstOrMutableVehicleProject<Model> || ConstOrMutableSubsystem<Model>;

template <ElementKind kind>
struct ElementKindRecords;

template <auto records, auto name>
struct NamedInitialRecords {
    static constexpr auto kInitialRecords = records;
    static constexpr auto kInitialName = name;
    using InitialRecord =
        typename std::remove_cvref_t<decltype(std::declval<ProjectInitialState>().*
                                              records)>::value_type;

    static constexpr bool HasInitialRecord(const auto&) { return true; }
};

// Each Records() returns a pointer to the project's container of the kind's
// records. It is never null for a kind the vehicle definition declares; for a
// contact kind it is null while the project has no contact record.

template <>
struct ElementKindRecords<ElementKind::kRigidBody>
    : NamedInitialRecords<&ProjectInitialState::free_bodies, &FreeBodyInitialState::body_name> {
    using Record = configuration::VehicleRigidBodyDefinition;
    static constexpr char kInitialRecordsKey[] = "free_bodies";
    static constexpr bool HasInitialRecord(const Record& record) {
        return record.moves_freely_in_world;
    }
    static constexpr std::string_view kKindDescription = "rigid body";
    static constexpr std::string_view kKindWord = "rigid_body";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.rigid_bodies;
    }
};

template <>
struct ElementKindRecords<ElementKind::kFixedFrame> {
    using Record = configuration::VehicleFixedFrameDefinition;
    static constexpr std::string_view kKindDescription = "fixed frame";
    static constexpr std::string_view kKindWord = "fixed_frame";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.fixed_frames;
    }
};

template <>
struct ElementKindRecords<ElementKind::kAngleDrivenFrame> {
    using Record = configuration::VehicleAngleDrivenFrameDefinition;
    static constexpr std::string_view kKindDescription = "angle-driven frame";
    static constexpr std::string_view kKindWord = "angle_driven_frame";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.angle_driven_frames;
    }
};

template <>
struct ElementKindRecords<ElementKind::kRevoluteJoint>
    : NamedInitialRecords<&ProjectInitialState::revolute_joints,
                          &configuration::RevoluteJointStartupState::joint_name> {
    using Record = configuration::VehicleRevoluteJointDefinition;
    static constexpr char kInitialRecordsKey[] = "revolute_joints";
    static constexpr std::string_view kKindDescription = "revolute joint";
    static constexpr std::string_view kKindWord = "revolute_joint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.revolute_joints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kBallRpyJoint>
    : NamedInitialRecords<&ProjectInitialState::ball_rpy_joints,
                          &configuration::BallRpyJointStartupState::joint_name> {
    using Record = configuration::VehicleBallRpyJointDefinition;
    static constexpr char kInitialRecordsKey[] = "ball_rpy_joints";
    static void SetInitialDefaults(InitialRecord& initial, const Record& joint) {
        initial.roll_pitch_yaw_angles_radians = joint.default_roll_pitch_yaw_angles_radians;
    }
    static constexpr std::string_view kKindDescription = "Ball-RPY joint";
    static constexpr std::string_view kKindWord = "ball_rpy_joint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.ball_rpy_joints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kPrismaticJoint>
    : NamedInitialRecords<&ProjectInitialState::prismatic_joints,
                          &configuration::PrismaticJointInitialState::joint_name> {
    using Record = configuration::VehiclePrismaticJointDefinition;
    static constexpr char kInitialRecordsKey[] = "prismatic_joints";
    static constexpr std::string_view kKindDescription = "prismatic joint";
    static constexpr std::string_view kKindWord = "prismatic_joint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.prismatic_joints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kWeldJoint> {
    using Record = configuration::VehicleWeldJointDefinition;
    static constexpr std::string_view kKindDescription = "weld joint";
    static constexpr std::string_view kKindWord = "weld_joint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.weld_joints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kTranslationalSpringDamper>
    : NamedInitialRecords<&ProjectInitialState::translational_spring_dampers,
                          &configuration::TranslationalSpringDamperNominalForce::element_name> {
    using Record = configuration::VehicleTranslationalSpringDamperDefinition;
    static constexpr char kInitialRecordsKey[] = "translational_spring_dampers";
    static constexpr std::string_view kKindDescription = "translational spring-damper";
    static constexpr std::string_view kKindWord = "translational_spring_damper";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.translational_spring_dampers;
    }
};

template <>
struct ElementKindRecords<ElementKind::kRollSpringDamperCouple> {
    using Record = configuration::VehicleRollSpringDamperCoupleDefinition;
    static constexpr std::string_view kKindDescription = "roll spring-damper couple";
    static constexpr std::string_view kKindWord = "roll_spring_damper_couple";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.roll_spring_damper_couples;
    }
};

template <>
struct ElementKindRecords<ElementKind::kSeriesSpringViscousDamper>
    : NamedInitialRecords<&ProjectInitialState::series_spring_viscous_dampers,
                          &configuration::SeriesSpringViscousDamperForceState::element_name> {
    using Record = configuration::VehicleSeriesSpringViscousDamperDefinition;
    static constexpr char kInitialRecordsKey[] = "series_spring_viscous_dampers";
    static constexpr std::string_view kKindDescription = "series spring-viscous damper";
    static constexpr std::string_view kKindWord = "series_spring_viscous_damper";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.series_spring_viscous_dampers;
    }
};

template <>
struct ElementKindRecords<ElementKind::kPointToPointSeriesSpringBilinearDamper>
    : NamedInitialRecords<
          &ProjectInitialState::point_to_point_series_spring_bilinear_dampers,
          &configuration::PointToPointSeriesSpringBilinearDamperForceState::element_name> {
    using Record = configuration::VehiclePointToPointSeriesSpringBilinearDamperDefinition;
    static constexpr char kInitialRecordsKey[] = "point_to_point_series_spring_bilinear_dampers";
    static constexpr std::string_view kKindDescription =
        "point-to-point series spring-bilinear damper";
    static constexpr std::string_view kKindWord = "point_to_point_series_spring_bilinear_damper";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements
                    .point_to_point_series_spring_bilinear_dampers;
    }
};

template <>
struct ElementKindRecords<ElementKind::kSaturatedPiecewiseLinearDamper> {
    using Record = configuration::VehicleSaturatedPiecewiseLinearDamperDefinition;
    static constexpr std::string_view kKindDescription = "saturated piecewise-linear damper";
    static constexpr std::string_view kKindWord = "saturated_piecewise_linear_damper";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.saturated_piecewise_linear_dampers;
    }
};

template <>
struct ElementKindRecords<ElementKind::kReferenceFrameLinearBushing> {
    using Record = configuration::VehicleReferenceFrameLinearBushingDefinition;
    static constexpr std::string_view kKindDescription = "reference-frame linear bushing";
    static constexpr std::string_view kKindWord = "reference_frame_linear_bushing";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.reference_frame_linear_bushings;
    }
};

template <>
struct ElementKindRecords<ElementKind::kPointToPointLinearSpringDamper> {
    using Record = configuration::PointToPointLinearSpringDamperDefinition;
    static constexpr std::string_view kKindDescription = "point-to-point linear spring-damper";
    static constexpr std::string_view kKindWord = "point_to_point_linear_spring_damper";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.point_to_point_linear_spring_dampers;
    }
};

template <>
struct ElementKindRecords<ElementKind::kPointToPointHystereticSpring>
    : NamedInitialRecords<&ProjectInitialState::point_to_point_hysteretic_springs,
                          &configuration::PointToPointHystereticSpringNominalForce::element_name> {
    using Record = configuration::PointToPointHystereticSpringDefinition;
    static constexpr char kInitialRecordsKey[] = "point_to_point_hysteretic_springs";
    static constexpr std::string_view kKindDescription = "point-to-point hysteretic spring";
    static constexpr std::string_view kKindWord = "point_to_point_hysteretic_spring";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.force_elements.point_to_point_hysteretic_springs;
    }
};

template <>
struct ElementKindRecords<ElementKind::kFramePairConstraint> {
    using Record = configuration::VehicleFramePairConstraintDefinition;
    static constexpr std::string_view kKindDescription = "frame pair constraint";
    static constexpr std::string_view kKindWord = "frame_pair_constraint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.frame_pair_constraints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kDistanceConstraint> {
    using Record = configuration::VehicleDistanceConstraintDefinition;
    static constexpr std::string_view kKindDescription = "distance constraint";
    static constexpr std::string_view kKindWord = "distance_constraint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.distance_constraints;
    }
};

template <>
struct ElementKindRecords<ElementKind::kCoordinateCouplingConstraint> {
    using Record = configuration::VehicleCoordinateCouplingDefinition;
    static constexpr std::string_view kKindDescription = "coordinate coupling";
    static constexpr std::string_view kKindWord = "coordinate_coupling_constraint";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.coordinate_couplings;
    }
};

template <>
struct ElementKindRecords<ElementKind::kContactCarrier>
    : NamedInitialRecords<&ProjectInitialState::contact_carriers,
                          &CarrierTargetSupportForces::carrier_name> {
    using Record = configuration::VehicleContactCarrierDeclaration;
    static constexpr char kInitialRecordsKey[] = "contact_carriers";
    static constexpr std::string_view kKindDescription = "contact carrier";
    static constexpr std::string_view kKindWord = "contact_carrier";
    static constexpr std::string_view kContainerDescription = "the project's wheel-rail contact record";
    static constexpr std::string Record::* kElementName = &Record::carrier_name;
    static auto* Records(ConstOrMutableVehicleProject auto& project) {
        auto* declaration = RootContactDeclaration(project);
        return declaration ? &declaration->carriers : nullptr;
    }
    static auto* Records(ConstOrMutableSubsystem auto& model) {
        return model.wheel_rail_contact_declaration ? &model.wheel_rail_contact_declaration->carriers : nullptr;
    }
};

template <>
struct ElementKindRecords<ElementKind::kContactInterface> {
    using Record = configuration::VehicleContactInterfaceDeclaration;
    static constexpr std::string_view kKindDescription = "contact interface";
    static constexpr std::string_view kKindWord = "contact_interface";
    static constexpr std::string_view kContainerDescription = "the project's wheel-rail contact record";
    static constexpr std::string Record::* kElementName = &Record::interface_name;
    static auto* Records(ConstOrMutableVehicleProject auto& project) {
        auto* declaration = RootContactDeclaration(project);
        return declaration ? &declaration->interfaces : nullptr;
    }
    static auto* Records(ConstOrMutableSubsystem auto& model) {
        return model.wheel_rail_contact_declaration ? &model.wheel_rail_contact_declaration->interfaces : nullptr;
    }
};

template <>
struct ElementKindRecords<ElementKind::kTyreRoadContact>
    : NamedInitialRecords<&ProjectInitialState::tyre_lateral_forces,
                          &configuration::TyreLateralForceInitialState::tyre_name> {
    using Record = forces::TyreRoadContactDefinition;
    static constexpr char kInitialRecordsKey[] = "tyre_lateral_forces";
    static constexpr std::string_view kKindDescription = "tyre road contact";
    static constexpr std::string_view kKindWord = "tyre_road_contact";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.tyre_road_contacts;
    }
};

template <>
struct ElementKindRecords<ElementKind::kActiveTorqueCouple> {
    using Record = forces::ActiveTorqueCoupleDefinition;
    static constexpr std::string_view kKindDescription = "active torque couple";
    static constexpr std::string_view kKindWord = "active_torque_couple";
    static constexpr std::string Record::* kElementName = &Record::channel_name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return &project.vehicle_definition.active_torque_couples;
    }
};

template <>
struct ElementKindRecords<ElementKind::kVisualBox> {
    using Record = VisualBox;
    static constexpr std::string_view kKindDescription = "visual box";
    static constexpr std::string_view kKindWord = "visual_box";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return project.visual_definition ? &project.visual_definition->boxes : nullptr;
    }
};

template <>
struct ElementKindRecords<ElementKind::kVisualCylinder> {
    using Record = VisualCylinder;
    static constexpr std::string_view kKindDescription = "visual cylinder";
    static constexpr std::string_view kKindWord = "visual_cylinder";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return project.visual_definition ? &project.visual_definition->cylinders : nullptr;
    }
};

template <>
struct ElementKindRecords<ElementKind::kVisualSphere> {
    using Record = VisualSphere;
    static constexpr std::string_view kKindDescription = "visual sphere";
    static constexpr std::string_view kKindWord = "visual_sphere";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return project.visual_definition ? &project.visual_definition->spheres : nullptr;
    }
};

template <>
struct ElementKindRecords<ElementKind::kVisualAxes> {
    using Record = VisualAxes;
    static constexpr std::string_view kKindDescription = "visual axes";
    static constexpr std::string_view kKindWord = "visual_axes";
    static constexpr std::string Record::* kElementName = &Record::name;
    static auto* Records(ProjectOrSubsystem auto& project) {
        return project.visual_definition ? &project.visual_definition->axes : nullptr;
    }
};

// Calls `visitor` with ElementKindRecords<kind>{} for the `kind` given at run
// time and returns what it returns, which must be one type for every kind.
//
// Throws std::invalid_argument when `kind` is none of ElementKind's
// enumerators, which only a cast can produce.
template <typename Visitor>
decltype(auto) VisitElementKind(ElementKind kind, Visitor&& visitor) {
    switch (kind) {
        case ElementKind::kRigidBody:
            return visitor(ElementKindRecords<ElementKind::kRigidBody>{});
        case ElementKind::kFixedFrame:
            return visitor(ElementKindRecords<ElementKind::kFixedFrame>{});
        case ElementKind::kAngleDrivenFrame:
            return visitor(ElementKindRecords<ElementKind::kAngleDrivenFrame>{});
        case ElementKind::kRevoluteJoint:
            return visitor(ElementKindRecords<ElementKind::kRevoluteJoint>{});
        case ElementKind::kBallRpyJoint:
            return visitor(ElementKindRecords<ElementKind::kBallRpyJoint>{});
        case ElementKind::kPrismaticJoint:
            return visitor(ElementKindRecords<ElementKind::kPrismaticJoint>{});
        case ElementKind::kWeldJoint:
            return visitor(ElementKindRecords<ElementKind::kWeldJoint>{});
        case ElementKind::kTranslationalSpringDamper:
            return visitor(ElementKindRecords<ElementKind::kTranslationalSpringDamper>{});
        case ElementKind::kRollSpringDamperCouple:
            return visitor(ElementKindRecords<ElementKind::kRollSpringDamperCouple>{});
        case ElementKind::kSeriesSpringViscousDamper:
            return visitor(ElementKindRecords<ElementKind::kSeriesSpringViscousDamper>{});
        case ElementKind::kPointToPointSeriesSpringBilinearDamper:
            return visitor(
                ElementKindRecords<ElementKind::kPointToPointSeriesSpringBilinearDamper>{});
        case ElementKind::kSaturatedPiecewiseLinearDamper:
            return visitor(ElementKindRecords<ElementKind::kSaturatedPiecewiseLinearDamper>{});
        case ElementKind::kReferenceFrameLinearBushing:
            return visitor(ElementKindRecords<ElementKind::kReferenceFrameLinearBushing>{});
        case ElementKind::kPointToPointLinearSpringDamper:
            return visitor(ElementKindRecords<ElementKind::kPointToPointLinearSpringDamper>{});
        case ElementKind::kPointToPointHystereticSpring:
            return visitor(ElementKindRecords<ElementKind::kPointToPointHystereticSpring>{});
        case ElementKind::kFramePairConstraint:
            return visitor(ElementKindRecords<ElementKind::kFramePairConstraint>{});
        case ElementKind::kDistanceConstraint:
            return visitor(ElementKindRecords<ElementKind::kDistanceConstraint>{});
        case ElementKind::kCoordinateCouplingConstraint:
            return visitor(ElementKindRecords<ElementKind::kCoordinateCouplingConstraint>{});
        case ElementKind::kContactCarrier:
            return visitor(ElementKindRecords<ElementKind::kContactCarrier>{});
        case ElementKind::kContactInterface:
            return visitor(ElementKindRecords<ElementKind::kContactInterface>{});
        case ElementKind::kTyreRoadContact:
            return visitor(ElementKindRecords<ElementKind::kTyreRoadContact>{});
        case ElementKind::kActiveTorqueCouple:
            return visitor(ElementKindRecords<ElementKind::kActiveTorqueCouple>{});
        case ElementKind::kVisualBox:
            return visitor(ElementKindRecords<ElementKind::kVisualBox>{});
        case ElementKind::kVisualCylinder:
            return visitor(ElementKindRecords<ElementKind::kVisualCylinder>{});
        case ElementKind::kVisualSphere:
            return visitor(ElementKindRecords<ElementKind::kVisualSphere>{});
        case ElementKind::kVisualAxes:
            return visitor(ElementKindRecords<ElementKind::kVisualAxes>{});
    }
    throw std::invalid_argument("vehicle project element kind " +
                                std::to_string(std::to_underlying(kind)) +
                                " is none of the element kinds");
}

template <typename Kind>
concept KindWithInitialRecord = requires { typename Kind::InitialRecord; };

template <typename Visitor>
void VisitInitialRecordKinds(Visitor&& visitor) {
    for (const ElementKind kind : kElementKinds) {
        VisitElementKind(kind, [&]<typename Kind>(Kind records) {
            if constexpr (KindWithInitialRecord<Kind>) {
                visitor(records);
            }
        });
    }
}

template <KindWithInitialRecord Kind>
void AddDefaultInitialRecord(VehicleProject& project, const typename Kind::Record& record) {
    if (Kind::HasInitialRecord(record)) {
        auto& initial = (project.initial_state.*Kind::kInitialRecords).emplace_back();
        initial.*Kind::kInitialName = record.*Kind::kElementName;
        if constexpr (requires { Kind::SetInitialDefaults(initial, record); }) {
            Kind::SetInitialDefaults(initial, record);
        }
    }
}

// The record of the element of KindRecords' kind named `name`, sharing the
// project's constness, or null when the project has none; a contact kind has
// none while the project has no contact record.
template <typename KindRecords, ProjectOrSubsystem Project>
auto* FindElementRecord(Project& project, const std::string& name) {
    auto* const records = KindRecords::Records(project);
    using RecordPointer = decltype(records->data());
    if (records == nullptr) {
        return RecordPointer{nullptr};
    }
    const auto found = std::ranges::find(*records, name, KindRecords::kElementName);
    return found == records->end() ? RecordPointer{nullptr} : std::to_address(found);
}

// Whether the project contains `element`.
inline bool ContainsElement(const ProjectOrSubsystem auto& project, const ElementReference& element) {
    return VisitElementKind(element.kind, [&project, &element]<typename KindRecords>(KindRecords) {
        return FindElementRecord<KindRecords>(project, element.name) != nullptr;
    });
}

// How a diagnostic names a kind: its kKindDescription, "rigid body".
inline std::string_view DescribeElementKind(ElementKind kind) {
    return VisitElementKind(
        kind, []<typename KindRecords>(KindRecords) { return KindRecords::kKindDescription; });
}

// How a diagnostic names an element: its kind and its name, "rigid body
// 'carbody'".
inline std::string DescribeElement(const ElementReference& element) {
    return std::string(DescribeElementKind(element.kind)) + " '" + element.name + "'";
}

// The word a project file and the modelling service write a kind as: its
// kKindWord, "rigid_body".
inline std::string_view ElementKindWord(ElementKind kind) {
    return VisitElementKind(
        kind, []<typename KindRecords>(KindRecords) { return KindRecords::kKindWord; });
}

// The kind written as `word`, or none when no kind is.
inline std::optional<ElementKind> FindElementKindWrittenAs(std::string_view word) {
    const auto written = std::ranges::find_if(
        kElementKinds, [word](ElementKind kind) { return ElementKindWord(kind) == word; });
    if (written == kElementKinds.end()) {
        return std::nullopt;
    }
    return *written;
}

}  // namespace orvd::vehicle_project
