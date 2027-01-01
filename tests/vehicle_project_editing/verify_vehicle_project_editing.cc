#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <numeric>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"
#include "vehicle_project/configuration_record_comparison.h"
#include "vehicle_project/vehicle_project_comparison.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// The editing layer, verified by properties rather than recorded outputs:
// every property of every element kind is described, read from the member of
// its name, a rotation as its matrix and angles, and editable; a reference
// states the kinds it
// may name and whether it may name none, a token its choices and a curve its
// row fields, as stated here from the contract; every property but a name,
// which the structural editing verification covers, is written to its own
// member and to nothing else, and a rigid body has no property saying whether
// it moves freely, which its attachment states; an edit of a GZ18 primary
// suspension changes that one member and is undone and redone with a revision
// that only increases; each kind of refused edit names its element and
// property and changes nothing; both bundled vehicles pass the
// mechanical check, and a project the assembly refuses is reported, not
// thrown, while the older preview stays; a project a vehicle file's
// declaration rules refuse, or stating no gravity, is refused before any
// assembly; the preview follows edits to a body's initial position,
// puts every force-element end, frame and joint
// where its body's pose takes it, puts every wheel the lateral datum
// magnitude from its carrier's origin along an outward axis pointing to the
// wheel's side and matches the railway start-up poses.

namespace {

using namespace orvd;
using configuration_record_comparison::Members;
using configuration_record_comparison::Same;
using editing_verification::Fail;
using editing_verification::PlacedProject;
using editing_verification::ReferenceVehicle;
using editing_verification::Require;
using editing_verification::RequireCheckRefusal;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::FreeBodyInitialState;
using vehicle_project::VehicleProject;
using vehicle_project_comparison::SameProject;
using vehicle_project_editing::ElementOwnName;
using vehicle_project_editing::MechanicalCheckReport;
using vehicle_project_editing::ProjectSettings;
using vehicle_project_editing::PropertyDescription;
using vehicle_project_editing::PropertyOrientation;
using vehicle_project_editing::PropertyReading;
using vehicle_project_editing::PropertySubject;
using vehicle_project_editing::PropertyToken;
using vehicle_project_editing::PropertyValue;
using vehicle_project_editing::PropertyValueKind;
using vehicle_project_editing::ReferencedElementName;
using vehicle_project_editing::RigidBodyDrawing;
using vehicle_project_editing::ReferenceNumberRows;
using vehicle_project_editing::SaturatedPiecewiseLinearDamperCurve;
using vehicle_project_editing::SubjectEditRefusal;
using vehicle_project_editing::VehicleProjectEditingSession;
using vehicle_project_editing::VehicleProjectPreview;
using vehicle_project_editing::WheelDrawing;

// The preview and this test compose the same rigid transforms in different
// orders, so they agree to a few rounding steps of the largest coordinate
// involved, at most about twenty metres across a vehicle; 64 steps are
// allowed.
constexpr double kCompositionToleranceMeters = 64.0 * std::numeric_limits<double>::epsilon() * 20.0;
constexpr double kCompositionToleranceRadians = 64.0 * std::numeric_limits<double>::epsilon();

std::string Describe(const ElementReference& element) {
    return "element '" + element.name + "' of kind " +
           std::to_string(std::to_underlying(element.kind));
}

std::string Scientific(double value) {
    std::ostringstream text;
    text << std::scientific << std::setprecision(3) << value;
    return text.str();
}

// The record of `records` named `name`.
template <typename Record>
const Record& Named(const std::vector<Record>& records, const std::string& name) {
    const auto found = std::ranges::find(records, name, &Record::name);
    Require(found != records.end(), "no record is named '" + name + "'");
    return *found;
}

// The kind each held type is, stated here independently of the library.
PropertyValueKind KindOfHeldValue(const PropertyValue& value) {
    return std::visit(
        [](const auto& held) {
            using Held = std::remove_cvref_t<decltype(held)>;
            if constexpr (std::is_same_v<Held, double>) {
                return PropertyValueKind::kNumber;
            } else if constexpr (std::is_same_v<Held, Eigen::Vector3d>) {
                return PropertyValueKind::kVector3;
            } else if constexpr (std::is_same_v<Held, PropertyOrientation>) {
                return PropertyValueKind::kRotation;
            } else if constexpr (std::is_same_v<Held, ElementOwnName>) {
                return PropertyValueKind::kElementName;
            } else if constexpr (std::is_same_v<Held, ReferencedElementName>) {
                return PropertyValueKind::kElementReference;
            } else if constexpr (std::is_same_v<Held, PropertyToken>) {
                return PropertyValueKind::kToken;
            } else if constexpr (std::is_same_v<Held, forces::TimeValue>) {
                return PropertyValueKind::kTimeValue;
            } else if constexpr (std::is_same_v<Held, ReferenceNumberRows>) {
                return PropertyValueKind::kReferenceNumberRows;
            } else {
                return PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve;
            }
        },
        value);
}

// An orientation as expected: the matrix bit for bit where one is expected,
// since reading never rewrites a record, and the angles to a few rounding
// steps, since they are computed.
bool SameOrientation(const PropertyOrientation& expected, const PropertyOrientation& actual) {
    constexpr double kAngleToleranceRadians = 1.0e-14;
    return (!expected.matrix.has_value() || expected.matrix == actual.matrix) &&
           expected.roll_pitch_yaw_radians.has_value() ==
               actual.roll_pitch_yaw_radians.has_value() &&
           (!expected.roll_pitch_yaw_radians.has_value() ||
            (*expected.roll_pitch_yaw_radians - *actual.roll_pitch_yaw_radians)
                    .cwiseAbs()
                    .maxCoeff() <= kAngleToleranceRadians);
}

bool SameValue(const PropertyValue& expected, const PropertyValue& actual) {
    return expected.index() == actual.index() &&
           std::visit(
               [&actual](const auto& expected_value) {
                   using Held = std::remove_cvref_t<decltype(expected_value)>;
                   if constexpr (std::is_same_v<Held, PropertyOrientation>) {
                       return SameOrientation(expected_value, std::get<Held>(actual));
                   } else {
                       return Same(expected_value, std::get<Held>(actual));
                   }
               },
               expected);
}

bool SameReading(const std::optional<PropertyValue>& expected,
                 const std::optional<PropertyValue>& actual) {
    return expected.has_value() == actual.has_value() &&
           (!expected.has_value() || SameValue(*expected, *actual));
}

// --- Property descriptions -------------------------------------------------

// One element of every kind, every member of it holding a value no other
// member of its record holds, so that a property can only read the value of
// the member it names. Its references name elements of the probe, which an
// edit requires of a reference it sets; the probe is read and edited, never
// checked.
VehicleProject MakePropertyProbeProject() {
    configuration::VehicleDefinition vehicle;
    vehicle.vehicle_name = "property_probe";
    vehicle.rigid_bodies = {
        {.name = "probe_body",
         .moves_freely_in_world = true,
         .mass_kilograms = 1.5,
         .center_of_mass_in_body_frame_meters = Eigen::Vector3d(2.1, 2.2, 2.3),
         .inertia_moments_about_center_of_mass_kilogram_square_meters =
             Eigen::Vector3d(3.1, 3.2, 3.3),
         .inertia_products_about_center_of_mass_kilogram_square_meters =
             Eigen::Vector3d(4.1, 4.2, 4.3)},
        {.name = "probe_jointed_body"},
        {.name = "probe_second_body", .moves_freely_in_world = true},
    };
    vehicle.fixed_frames = {
        {.name = "probe_frame",
         .body_name = "probe_jointed_body",
         .position_in_body_frame_meters = Eigen::Vector3d(6.1, 6.2, 6.3),
         .rotation_in_body_frame =
             Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix()}};
    vehicle.revolute_joints = {{.name = "probe_revolute_joint",
                                .parent_frame_name = "probe_frame",
                                .child_frame_name = "probe_jointed_body",
                                .axis_in_parent_frame = Eigen::Vector3d(7.1, 7.2, 7.3),
                                .damping_newton_metre_seconds_per_radian = 7.4}};
    vehicle.ball_rpy_joints = {
        {.name = "probe_ball_rpy_joint",
         .parent_frame_name = "probe_body",
         .child_frame_name = "probe_second_body",
         .default_roll_pitch_yaw_angles_radians = Eigen::Vector3d(8.1, 8.2, 8.3)}};
    vehicle.weld_joints = {{.name = "probe_weld_joint",
                            .parent_frame_name = "probe_frame",
                            .child_frame_name = "probe_second_body"}};
    vehicle.force_elements.translational_spring_dampers = {
        {.name = "probe_translational_spring_damper",
         .reference_frame_name = "probe_frame",
         .opposite_frame_name = "probe_body",
         .parameters = {.stiffness_newtons_per_meter = Eigen::Vector3d(9.1, 9.2, 9.3),
                        .damping_newton_seconds_per_meter = Eigen::Vector3d(10.1, 10.2, 10.3)}}};
    vehicle.force_elements.roll_spring_damper_couples = {
        {.name = "probe_roll_spring_damper_couple",
         .reference_frame_name = "probe_body",
         .opposite_frame_name = "probe_frame",
         .parameters = {.stiffness_newton_meters_per_radian = 11.1,
                        .damping_newton_meter_seconds_per_radian = 11.2}}};
    vehicle.force_elements.series_spring_viscous_dampers = {
        {.name = "probe_series_spring_viscous_damper",
         .reference_frame_name = "probe_frame",
         .opposite_frame_name = "probe_second_body",
         .axis = "lateral",
         .parameters = {.series_stiffness_newtons_per_meter = 12.1,
                        .series_damping_newton_seconds_per_meter = 12.2}}};
    vehicle.force_elements.point_to_point_series_spring_bilinear_dampers = {
        {.name = "probe_bilinear_damper",
         .reference_frame_name = "probe_second_body",
         .opposite_frame_name = "probe_frame",
         .parameters = {.series_stiffness_newtons_per_meter = 13.1,
                        .damping_below_knee_newton_seconds_per_meter = 13.2,
                        .knee_force_newtons = 13.3,
                        .damping_above_knee_newton_seconds_per_meter = 13.4}}};
    vehicle.force_elements.saturated_piecewise_linear_dampers = {
        {.name = "probe_saturated_damper",
         .reference_frame_name = "probe_jointed_body",
         .opposite_frame_name = "probe_frame",
         .axis = "longitudinal",
         .parameters = {.curve = {{0.0, 0.0}, {14.1, 14.2}}}}};
    vehicle.force_elements.reference_frame_linear_bushings = {
        {.name = "probe_bushing",
         .reference_frame_name = "probe_frame",
         .opposite_frame_name = "probe_jointed_body",
         .parameters = {
             .translational_stiffness_newtons_per_meter = Eigen::Vector3d(15.1, 15.2, 15.3),
             .translational_damping_newton_seconds_per_meter = Eigen::Vector3d(16.1, 16.2, 16.3),
             .rotational_damping_newton_meter_seconds_per_radian =
                 Eigen::Vector3d(17.1, 17.2, 17.3)}}};
    vehicle.force_elements.point_to_point_linear_spring_dampers = {
        {.name = "probe_linear_spring_damper",
         .reference_frame_name = "probe_body",
         .opposite_frame_name = "probe_jointed_body",
         .parameters = {.nominal_length_meters = 18.1,
                        .stiffness_newtons_per_meter = 18.2,
                        .damping_newton_seconds_per_meter = 18.3}}};
    vehicle.force_elements.point_to_point_hysteretic_springs = {
        {.name = "probe_hysteretic_spring",
         .reference_frame_name = "probe_jointed_body",
         .opposite_frame_name = "probe_body",
         .parameters = {.nominal_length_meters = 19.1,
                        .stiffness_newtons_per_meter = 19.2,
                        .hysteresis_ratio = 19.3,
                        .hysteresis_transition_speed_meters_per_second = 19.4}}};

    configuration::VehicleContactDeclaration contact;
    contact.carriers = {
        {.carrier_name = "probe_carrier",
         .body_name = "probe_body",
         .rotation_body_from_nonspinning_wheel_profile =
             Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()).toRotationMatrix()},
        {.carrier_name = "probe_second_carrier", .body_name = "probe_second_body"}};
    contact.interfaces = {
        {.interface_name = "probe_interface",
         .carrier_name = "probe_carrier",
         .wheel_body_name = "probe_jointed_body",
         .side = wheel_rail_contact::WheelSide::kLeft,
         .independent_wheel_revolute_joint_name = "probe_revolute_joint"},
        // A wheel that is not separately jointed names no joint.
        {.interface_name = "probe_interface_without_joint",
         .carrier_name = "probe_second_carrier",
         .wheel_body_name = "probe_body",
         .side = wheel_rail_contact::WheelSide::kRight,
         .independent_wheel_revolute_joint_name = std::nullopt},
    };

    return {
        .vehicle_definition = std::move(vehicle),
        .initial_state = {
            .free_bodies = {{"probe_body",
                             {5.0, 5.1, 5.2},
                             Eigen::Quaterniond(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY())),
                             {1, 2, 3},
                             {4, 5, 6}},
                            {.body_name = "probe_second_body"}},
            .revolute_joints = {{"probe_revolute_joint", 0.42, 0.54}},
            .ball_rpy_joints = {{"probe_ball_rpy_joint", {0.11, 0.22, 0.33}, {0.44, 0.55, 0.66}}},
            .series_spring_viscous_dampers = {{"probe_series_spring_viscous_damper", 31}},
            .point_to_point_series_spring_bilinear_dampers = {{"probe_bilinear_damper", -32}},
            .translational_spring_dampers = {{"probe_translational_spring_damper", {33, 34, 35}, {true, false, true}}},
            .point_to_point_hysteretic_springs = {{"probe_hysteretic_spring", -40.0, true}},
            .contact_carriers = {{"probe_carrier", 36, 37}, {"probe_second_carrier", 38, 39}}},
        .simulation = orvd::testing::kSimulationSettingsExample,
        .unpaired_contact = std::move(contact)};
}

struct ExpectedProperty {
    std::string name;
    PropertyValue value;
};

struct ExpectedElementKind {
    ElementKind kind;
    std::string element_name;
    // How many properties the kind must have: the members of its record,
    // counted by the structured binding in Members(), and its initial values.
    // Body attachment has its own control.
    std::size_t property_count;
    // Each property name paired with the probe member of the same name.
    std::vector<ExpectedProperty> properties;
};

template <typename Record>
std::size_t MemberCount(const Record& record) {
    constexpr auto count = std::tuple_size_v<decltype(Members(record))>;
    if constexpr (requires { record.parameters; }) {
        // The file order is not an editable property.
        constexpr std::size_t order_fields = requires { record.force_element_order; } ? 1 : 0;
        return count - 1 - order_fields + MemberCount(record.parameters);
    }
    return count;
}

// The token a wheel side is written as, stated here independently of the
// library.
std::string WheelSideToken(wheel_rail_contact::WheelSide side) {
    return side == wheel_rail_contact::WheelSide::kLeft ? "left" : "right";
}

std::vector<ExpectedElementKind> ExpectedProbeProperties(const VehicleProject& probe) {
    const configuration::VehicleDefinition& vehicle = probe.vehicle_definition;
    const auto& declaration = *vehicle_project::RootContactDeclaration(probe);
    const auto& body = vehicle.rigid_bodies.front();
    const FreeBodyInitialState& pose = probe.initial_state.free_bodies.front();
    const auto& frame = vehicle.fixed_frames.front();
    const auto& revolute = vehicle.revolute_joints.front();
    const auto& ball_rpy = vehicle.ball_rpy_joints.front();
    const auto& weld = vehicle.weld_joints.front();
    const auto& translational = vehicle.force_elements.translational_spring_dampers.front();
    const auto& roll = vehicle.force_elements.roll_spring_damper_couples.front();
    const auto& series = vehicle.force_elements.series_spring_viscous_dampers.front();
    const auto& bilinear =
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.front();
    const auto& saturated = vehicle.force_elements.saturated_piecewise_linear_dampers.front();
    const auto& bushing = vehicle.force_elements.reference_frame_linear_bushings.front();
    const auto& linear = vehicle.force_elements.point_to_point_linear_spring_dampers.front();
    const auto& hysteretic = vehicle.force_elements.point_to_point_hysteretic_springs.front();
    const auto& carrier = declaration.carriers.front();
    const auto& interface = declaration.interfaces.front();
    const auto own_name = [](const std::string& name) { return ElementOwnName{name}; };
    const auto reference = [](const std::optional<std::string>& name) {
        return ReferencedElementName{name};
    };
    return {
        {ElementKind::kRigidBody,
         body.name,
         MemberCount(body) - 1 + 4,
         {{"name", own_name(body.name)},
          {"mass_kilograms", body.mass_kilograms},
          {"center_of_mass_in_body_frame_meters", body.center_of_mass_in_body_frame_meters},
          {"inertia_moments_about_center_of_mass_kilogram_square_meters",
           body.inertia_moments_about_center_of_mass_kilogram_square_meters},
          {"inertia_products_about_center_of_mass_kilogram_square_meters",
           body.inertia_products_about_center_of_mass_kilogram_square_meters},
          {"initial_state.position_meters", pose.position_meters},
          // A half radian about y, as the probe's pose is turned.
          {"initial_state.rotation_reference_from_body",
           PropertyOrientation{.roll_pitch_yaw_radians = Eigen::Vector3d(0.0, 0.5, 0.0),
                               .matrix = pose.rotation_reference_from_body.toRotationMatrix()}},
          {"initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_"
           "second",
           Eigen::Vector3d(1, 2, 3)},
          {"initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_"
           "second",
           Eigen::Vector3d(4, 5, 6)}}},
        {ElementKind::kFixedFrame,
         frame.name,
         MemberCount(frame),
         {{"name", own_name(frame.name)},
          {"body_name", reference(frame.body_name)},
          {"position_in_body_frame_meters", frame.position_in_body_frame_meters},
          // 0.3 radian about z, as the probe's frame is turned.
          {"rotation_in_body_frame",
           PropertyOrientation{.roll_pitch_yaw_radians = Eigen::Vector3d(0.0, 0.0, 0.3),
                               .matrix = frame.rotation_in_body_frame}}}},
        {ElementKind::kRevoluteJoint,
         revolute.name,
         MemberCount(revolute) + 2,
         {{"name", own_name(revolute.name)},
          {"parent_frame_name", reference(revolute.parent_frame_name)},
          {"child_frame_name", reference(revolute.child_frame_name)},
          {"axis_in_parent_frame", revolute.axis_in_parent_frame},
          {"damping_newton_metre_seconds_per_radian",
           revolute.damping_newton_metre_seconds_per_radian},
          {"initial_state.position_radians", 0.42},
          {"initial_state.angular_rate_radians_per_second", 0.54}}},
        {ElementKind::kBallRpyJoint,
         ball_rpy.name,
         MemberCount(ball_rpy) + 2,
         {{"name", own_name(ball_rpy.name)},
          {"parent_frame_name", reference(ball_rpy.parent_frame_name)},
          {"child_frame_name", reference(ball_rpy.child_frame_name)},
          {"default_roll_pitch_yaw_angles_radians", ball_rpy.default_roll_pitch_yaw_angles_radians},
          {"initial_state.roll_pitch_yaw_angles_radians", Eigen::Vector3d(0.11, 0.22, 0.33)},
          {"initial_state.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_"
           "per_second",
           Eigen::Vector3d(0.44, 0.55, 0.66)}}},
        {ElementKind::kWeldJoint,
         weld.name,
         MemberCount(weld),
         {{"name", own_name(weld.name)},
          {"parent_frame_name", reference(weld.parent_frame_name)},
          {"child_frame_name", reference(weld.child_frame_name)}}},
        {ElementKind::kTranslationalSpringDamper,
         translational.name,
         MemberCount(translational) + 2,
         {{"name", own_name(translational.name)},
          {"reference_frame_name", reference(translational.reference_frame_name)},
          {"opposite_frame_name", reference(translational.opposite_frame_name)},
          {"stiffness_newtons_per_meter", translational.parameters.stiffness_newtons_per_meter},
          {"damping_newton_seconds_per_meter",
           translational.parameters.damping_newton_seconds_per_meter},
          {"initial_state.force_on_reference_end_in_reference_frame_newtons",
           Eigen::Vector3d(33, 34, 35)},
          {"initial_state.components_kept_by_preload", PropertyToken{"xz"}}}},
        {ElementKind::kRollSpringDamperCouple,
         roll.name,
         MemberCount(roll),
         {{"name", own_name(roll.name)},
          {"reference_frame_name", reference(roll.reference_frame_name)},
          {"opposite_frame_name", reference(roll.opposite_frame_name)},
          {"stiffness_newton_meters_per_radian",
           roll.parameters.stiffness_newton_meters_per_radian},
          {"damping_newton_meter_seconds_per_radian",
           roll.parameters.damping_newton_meter_seconds_per_radian}}},
        {ElementKind::kSeriesSpringViscousDamper,
         series.name,
         MemberCount(series) + 1,
         {{"name", own_name(series.name)},
          {"reference_frame_name", reference(series.reference_frame_name)},
          {"opposite_frame_name", reference(series.opposite_frame_name)},
          {"axis", PropertyToken{series.axis}},
          {"series_stiffness_newtons_per_meter",
           series.parameters.series_stiffness_newtons_per_meter},
          {"series_damping_newton_seconds_per_meter",
           series.parameters.series_damping_newton_seconds_per_meter},
          {"initial_state.reference_end_axial_force_newtons", 31.0}}},
        {ElementKind::kPointToPointSeriesSpringBilinearDamper,
         bilinear.name,
         MemberCount(bilinear) + 1,
         {{"name", own_name(bilinear.name)},
          {"reference_frame_name", reference(bilinear.reference_frame_name)},
          {"opposite_frame_name", reference(bilinear.opposite_frame_name)},
          {"series_stiffness_newtons_per_meter",
           bilinear.parameters.series_stiffness_newtons_per_meter},
          {"damping_below_knee_newton_seconds_per_meter",
           bilinear.parameters.damping_below_knee_newton_seconds_per_meter},
          {"knee_force_newtons", bilinear.parameters.knee_force_newtons},
          {"damping_above_knee_newton_seconds_per_meter",
           bilinear.parameters.damping_above_knee_newton_seconds_per_meter},
          {"initial_state.reference_end_axial_force_newtons", -32.0}}},
        {ElementKind::kSaturatedPiecewiseLinearDamper,
         saturated.name,
         MemberCount(saturated),
         {{"name", own_name(saturated.name)},
          {"reference_frame_name", reference(saturated.reference_frame_name)},
          {"opposite_frame_name", reference(saturated.opposite_frame_name)},
          {"axis", PropertyToken{saturated.axis}},
          {"curve", saturated.parameters.curve}}},
        {ElementKind::kReferenceFrameLinearBushing,
         bushing.name,
         MemberCount(bushing),
         {{"name", own_name(bushing.name)},
          {"reference_frame_name", reference(bushing.reference_frame_name)},
          {"opposite_frame_name", reference(bushing.opposite_frame_name)},
          {"translational_stiffness_newtons_per_meter",
           bushing.parameters.translational_stiffness_newtons_per_meter},
          {"translational_damping_newton_seconds_per_meter",
           bushing.parameters.translational_damping_newton_seconds_per_meter},
          {"rotational_damping_newton_meter_seconds_per_radian",
           bushing.parameters.rotational_damping_newton_meter_seconds_per_radian}}},
        {ElementKind::kPointToPointLinearSpringDamper,
         linear.name,
         MemberCount(linear),
         {{"name", own_name(linear.name)},
          {"reference_frame_name", reference(linear.reference_frame_name)},
          {"opposite_frame_name", reference(linear.opposite_frame_name)},
          {"nominal_length_meters", linear.parameters.nominal_length_meters},
          {"stiffness_newtons_per_meter", linear.parameters.stiffness_newtons_per_meter},
          {"damping_newton_seconds_per_meter",
           linear.parameters.damping_newton_seconds_per_meter}}},
        {ElementKind::kPointToPointHystereticSpring,
         hysteretic.name,
         MemberCount(hysteretic) + 2,
         {{"name", own_name(hysteretic.name)},
          {"reference_frame_name", reference(hysteretic.reference_frame_name)},
          {"opposite_frame_name", reference(hysteretic.opposite_frame_name)},
          {"nominal_length_meters", hysteretic.parameters.nominal_length_meters},
          {"stiffness_newtons_per_meter", hysteretic.parameters.stiffness_newtons_per_meter},
          {"hysteresis_ratio", hysteretic.parameters.hysteresis_ratio},
          {"hysteresis_transition_speed_meters_per_second",
           hysteretic.parameters.hysteresis_transition_speed_meters_per_second},
          {"initial_state.axial_force_newtons", -40.0},
          {"initial_state.kept_by_preload", PropertyToken{"yes"}}}},
        {ElementKind::kContactCarrier,
         carrier.carrier_name,
         MemberCount(carrier) + 2,
         {{"carrier_name", own_name(carrier.carrier_name)},
          {"body_name", reference(carrier.body_name)},
          // 0.4 radian about x, as the probe's carrier is turned.
          {"rotation_body_from_nonspinning_wheel_profile",
           PropertyOrientation{.roll_pitch_yaw_radians = Eigen::Vector3d(0.4, 0.0, 0.0),
                               .matrix = carrier.rotation_body_from_nonspinning_wheel_profile}},
          {"initial_state.left_support_force_newtons", 36.0},
          {"initial_state.right_support_force_newtons", 37.0}}},
        {ElementKind::kContactInterface,
         interface.interface_name,
         MemberCount(interface),
         {{"interface_name", own_name(interface.interface_name)},
          {"carrier_name", reference(interface.carrier_name)},
          {"wheel_body_name", reference(interface.wheel_body_name)},
          {"side", PropertyToken{WheelSideToken(interface.side)}},
          {"independent_wheel_revolute_joint_name",
           reference(interface.independent_wheel_revolute_joint_name)}}},
    };
}

using PropertyName = std::pair<ElementKind, std::string>;

struct ExpectedReference {
    std::vector<ElementKind> referenced_kinds;
    bool may_name_none;
};

// Who names whom, stated here from the contract independently of the tables:
// a fixed frame names its rigid body; a joint or force element end names a
// body coordinate system, fixed frame or angle-driven frame; a carrier names its body; a
// contact interface names its carrier, its wheel body and, optionally, a
// revolute joint.
std::map<PropertyName, ExpectedReference> ExpectedReferences() {
    const std::vector<ElementKind> body{ElementKind::kRigidBody};
    const std::vector<ElementKind> frame{ElementKind::kRigidBody, ElementKind::kFixedFrame,
                                         ElementKind::kAngleDrivenFrame};
    std::map<PropertyName, ExpectedReference> references{
        {{ElementKind::kFixedFrame, "body_name"}, {body, false}},
        {{ElementKind::kContactCarrier, "body_name"}, {body, false}},
        {{ElementKind::kContactInterface, "carrier_name"}, {{ElementKind::kContactCarrier}, false}},
        {{ElementKind::kContactInterface, "wheel_body_name"}, {body, false}},
        {{ElementKind::kContactInterface, "independent_wheel_revolute_joint_name"},
         {{ElementKind::kRevoluteJoint}, true}},
    };
    for (const ElementKind joint :
         {ElementKind::kRevoluteJoint, ElementKind::kBallRpyJoint, ElementKind::kWeldJoint}) {
        references.insert({{joint, "parent_frame_name"}, {frame, false}});
        references.insert({{joint, "child_frame_name"}, {frame, false}});
    }
    for (const ElementKind force_element :
         {ElementKind::kTranslationalSpringDamper, ElementKind::kRollSpringDamperCouple,
          ElementKind::kSeriesSpringViscousDamper,
          ElementKind::kPointToPointSeriesSpringBilinearDamper,
          ElementKind::kSaturatedPiecewiseLinearDamper, ElementKind::kReferenceFrameLinearBushing,
          ElementKind::kPointToPointLinearSpringDamper,
          ElementKind::kPointToPointHystereticSpring}) {
        references.insert({{force_element, "reference_frame_name"}, {frame, false}});
        references.insert({{force_element, "opposite_frame_name"}, {frame, false}});
    }
    return references;
}

// Every token property's choices, stated here independently of the tables:
// the axes configuration's ParseAxis accepts, a wheel's two sides, and every
// set of the axes of a frame.
std::map<PropertyName, std::vector<std::string>> ExpectedTokenChoices() {
    const std::vector<std::string> axes{"longitudinal", "lateral", "vertical"};
    return {{{ElementKind::kSeriesSpringViscousDamper, "axis"}, axes},
            {{ElementKind::kSaturatedPiecewiseLinearDamper, "axis"}, axes},
            {{ElementKind::kContactInterface, "side"},
             {WheelSideToken(wheel_rail_contact::WheelSide::kLeft),
              WheelSideToken(wheel_rail_contact::WheelSide::kRight)}},
            {{ElementKind::kTranslationalSpringDamper, "initial_state.components_kept_by_preload"},
             {"none", "x", "y", "z", "xy", "xz", "yz", "xyz"}},
            {{ElementKind::kPointToPointHystereticSpring, "initial_state.kept_by_preload"},
             {"no", "yes"}}};
}

// What a description states beyond name, value kind and editability is what
// this test states for the property: a reference's kinds and whether it may
// name none, a token's choices, and a curve's row fields, which are the
// members of a curve point under their own names.
void RequireDescribedAsStated(const PropertyDescription& description, const PropertyName& property,
                              const std::string& what) {
    const std::map<PropertyName, ExpectedReference> references = ExpectedReferences();
    const auto reference = references.find(property);
    Require((description.value_kind == PropertyValueKind::kElementReference) ==
                (reference != references.end()),
            what + " is described as a reference where this test states none, or the reverse");
    Require(reference == references.end()
                ? description.referenced_kinds.empty() && !description.may_name_none
                : std::ranges::equal(description.referenced_kinds,
                                     reference->second.referenced_kinds) &&
                      description.may_name_none == reference->second.may_name_none,
            what + " is described as naming other kinds than stated here");

    const std::map<PropertyName, std::vector<std::string>> token_choices = ExpectedTokenChoices();
    const auto choices = token_choices.find(property);
    Require(
        (description.value_kind == PropertyValueKind::kToken) == (choices != token_choices.end()),
        what + " is described as a token where this test states none, or the reverse");
    Require(choices == token_choices.end()
                ? description.choices.empty()
                : std::ranges::equal(description.choices, choices->second),
            what + " is described with other choices than stated here");

    if (description.value_kind != PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve) {
        Require(description.row_fields.empty(), what + " is described with row fields");
        return;
    }
    const forces::SaturatedPiecewiseLinearDamperPoint point{
        .relative_velocity_meters_per_second = 21.1, .force_newtons = 21.2};
    const std::vector<std::pair<std::string, double>> members_by_name{
        {"relative_velocity_meters_per_second", point.relative_velocity_meters_per_second},
        {"force_newtons", point.force_newtons}};
    Require(description.row_fields.size() == MemberCount(point) &&
                std::ranges::equal(description.row_fields, members_by_name,
                                   [&point](const auto& field, const auto& member) {
                                       return field.name == member.first &&
                                              point.*field.member == member.second;
                                   }),
            what + " does not give every curve point member as a row field of its own name");
}

using PropertyKey = std::tuple<ElementKind, std::string, std::string>;

// Every property of every element of the given kinds, by element kind,
// element name and property name.
std::map<PropertyKey, std::optional<PropertyValue>> ReadEveryProperty(
    const VehicleProject& project, std::span<const ExpectedElementKind> kinds) {
    std::map<PropertyKey, std::optional<PropertyValue>> values;
    for (const ExpectedElementKind& kind : kinds) {
        for (const std::string& element_name :
             vehicle_project_editing::CollectElementNames(project, kind.kind)) {
            for (PropertyReading& reading : vehicle_project_editing::ReadSubjectProperties(
                     project, ElementReference{kind.kind, element_name})) {
                values.emplace(
                    PropertyKey{kind.kind, element_name, std::string(reading.description.name)},
                    std::move(reading.value));
            }
        }
    }
    return values;
}

void VerifyPropertiesReadTheirMembers(const VehicleProject& probe,
                                      std::span<const ExpectedElementKind> kinds) {
    for (const ExpectedElementKind& expected : kinds) {
        const ElementReference element{expected.kind, expected.element_name};
        Require(expected.properties.size() == expected.property_count,
                "this test lists " + std::to_string(expected.properties.size()) +
                    " properties for " + Describe(element) + ", whose kind needs " +
                    std::to_string(expected.property_count));
        const std::span<const PropertyDescription> descriptions =
            vehicle_project_editing::DescribeElementProperties(expected.kind);
        const std::vector<PropertyReading> readings =
            vehicle_project_editing::ReadSubjectProperties(probe, element);
        Require(descriptions.size() == expected.property_count &&
                    readings.size() == expected.property_count,
                Describe(element) + " is described or read with " +
                    std::to_string(descriptions.size()) + " or " + std::to_string(readings.size()) +
                    " properties instead of " + std::to_string(expected.property_count));
        for (std::size_t index = 0; index < descriptions.size(); ++index) {
            const PropertyDescription& description = descriptions[index];
            const PropertyDescription& read_description = readings[index].description;
            const ExpectedProperty& property = expected.properties[index];
            const std::string what = Describe(element) + " property '" + property.name + "'";
            Require(description.name == property.name,
                    what + " is described as '" + std::string(description.name) + "'");
            // These probe elements hold every value, so their readings carry
            // the kind's descriptions, editability included.
            Require(read_description.name == description.name &&
                        read_description.value_kind == description.value_kind &&
                        read_description.editable == description.editable,
                    what + " is read with another description");
            Require(description.value_kind == KindOfHeldValue(property.value),
                    what + " is described with the wrong value kind");
            Require(description.editable, what + " is not editable");
            RequireDescribedAsStated(description, {expected.kind, property.name}, what);
            Require(readings[index].value.has_value() &&
                        SameValue(property.value, *readings[index].value),
                    what + " does not read the member of that name");
        }
    }
}

// An attached body exposes its mechanical properties; an optional contact
// reference can still be edited when it has no value.
void VerifyAbsentValues(const VehicleProject& probe) {
    const auto reading_of = [&probe](const ElementReference& element,
                                     std::string_view property_name) {
        const std::vector<PropertyReading> readings =
            vehicle_project_editing::ReadSubjectProperties(probe, element);
        const auto reading =
            std::ranges::find_if(readings, [property_name](const PropertyReading& candidate) {
                return candidate.description.name == property_name;
            });
        Require(reading != readings.end(),
                Describe(element) + " has no property '" + std::string(property_name) + "'");
        return *reading;
    };
    const auto attached_body = vehicle_project_editing::ReadSubjectProperties(
        probe, ElementReference{ElementKind::kRigidBody, "probe_jointed_body"});
    Require(std::ranges::none_of(attached_body,
                                 [](const PropertyReading& reading) {
                                     return reading.description.name.starts_with("initial_state.");
                                 }),
            "an attached body has independent initial coordinates in its panel");
    const PropertyReading no_joint =
        reading_of({ElementKind::kContactInterface, "probe_interface_without_joint"},
                   "independent_wheel_revolute_joint_name");
    Require(no_joint.value.has_value() &&
                SameValue(ReferencedElementName{std::nullopt}, *no_joint.value) &&
                no_joint.description.editable,
            "an interface naming no independent-wheel joint does not read a reference naming "
            "none that can be edited");
}

// A rotation is written as its angles; other values are written as read.
PropertyValue ValueWrittenBack(const PropertyReading& reading) {
    const PropertyValue& value = reading.value.value();
    if (reading.description.value_kind == PropertyValueKind::kRotation) {
        return PropertyOrientation{.roll_pitch_yaw_radians =
                                       std::get<PropertyOrientation>(value).roll_pitch_yaw_radians};
    }
    return value;
}

// What a reading calls editable is exactly what an edit accepts: writing an
// editable reading's own value back is accepted, and an edit of every other
// reading, with a value of its kind, is refused.
void VerifyReadingsStateWhatEditsAccept(const VehicleProject& probe,
                                        std::span<const ExpectedElementKind> kinds) {
    VehicleProjectEditingSession session(probe, ORVD_TEST_DATA_ROOT);
    for (const ExpectedElementKind& kind : kinds) {
        for (const std::string& element_name :
             vehicle_project_editing::CollectElementNames(probe, kind.kind)) {
            const ElementReference element{kind.kind, element_name};
            for (const PropertyReading& reading :
                 vehicle_project_editing::ReadSubjectProperties(probe, element)) {
                const std::string property_name(reading.description.name);
                const std::string what = Describe(element) + " property '" + property_name + "'";
                const auto edited =
                    session.SetSubjectProperty(element, property_name, ValueWrittenBack(reading));
                if (reading.description.editable) {
                    Require(edited.has_value(),
                            what +
                                " reads as editable, but writing its own value back was "
                                "refused: " +
                                (edited.has_value() ? "" : edited.error().reason));
                    session.Undo();
                } else {
                    Require(!edited.has_value(),
                            what + " reads as not editable, but an edit of it was accepted");
                }
            }
        }
    }
    Require(SameProject(probe, session.project()),
            "writing editable readings back and refused edits changed the probe");
}

// Elements are listed in declaration order, and an element the project does
// not contain is refused by name.
void VerifyElementLookup(const VehicleProject& probe) {
    const std::vector<std::string> rigid_body_names =
        vehicle_project_editing::CollectElementNames(probe, ElementKind::kRigidBody);
    Require(rigid_body_names ==
                std::vector<std::string>{"probe_body", "probe_jointed_body", "probe_second_body"},
            "the probe's rigid bodies are not collected in declaration order");

    // Without a contact declaration there are no contact elements to read.
    VehicleProject without_contact = probe;
    without_contact.unpaired_contact = std::monostate{};
    Require(
        vehicle_project_editing::CollectElementNames(without_contact, ElementKind::kContactCarrier)
            .empty(),
        "a project without a contact record lists contact carriers");
    bool refused = false;
    try {
        (void)vehicle_project_editing::ReadSubjectProperties(
            without_contact, ElementReference{ElementKind::kContactCarrier, "probe_carrier"});
    } catch (const std::invalid_argument& error) {
        refused = std::string(error.what()).find("'probe_carrier'") != std::string::npos;
    }
    Require(refused,
            "reading a contact carrier of a project without contact record was not refused by "
            "name");
}

// A value of the same kind that differs from `value`, for a property whose
// reference or token is stated here: another element of a kind the reference
// may name, or none where it may name none, another choice of a token, a
// curve with one more point, and numbers moved by a different amount each.
PropertyValue ChangedValue(const VehicleProject& probe, const PropertyName& property,
                           const PropertyValue& value) {
    return std::visit(
        [&](const auto& held) -> PropertyValue {
            using Held = std::remove_cvref_t<decltype(held)>;
            if constexpr (std::is_same_v<Held, double>) {
                return held + 1000.0;
            } else if constexpr (std::is_same_v<Held, Eigen::Vector3d>) {
                return Eigen::Vector3d(held + Eigen::Vector3d(1000.0, 2000.0, 3000.0));
            } else if constexpr (std::is_same_v<Held, ReferencedElementName>) {
                const ExpectedReference reference = ExpectedReferences().at(property);
                if (reference.may_name_none && held.name.has_value()) {
                    return ReferencedElementName{std::nullopt};
                }
                for (const ElementKind kind : reference.referenced_kinds) {
                    for (const std::string& name :
                         vehicle_project_editing::CollectElementNames(probe, kind)) {
                        if (name != held.name) {
                            return ReferencedElementName{name};
                        }
                    }
                }
                Fail("the probe has no other element that '" + property.second + "' may name");
            } else if constexpr (std::is_same_v<Held, PropertyToken>) {
                const std::vector<std::string> choices = ExpectedTokenChoices().at(property);
                for (const std::string& choice : choices) {
                    if (choice != held.token) {
                        return PropertyToken{choice};
                    }
                }
                Fail("'" + property.second + "' has no other choice");
            } else if constexpr (std::is_same_v<Held, SaturatedPiecewiseLinearDamperCurve>) {
                SaturatedPiecewiseLinearDamperCurve curve = held;
                curve.push_back({.relative_velocity_meters_per_second =
                                     curve.back().relative_velocity_meters_per_second + 1.0,
                                 .force_newtons = curve.back().force_newtons + 2.0});
                return curve;
            } else if constexpr (std::is_same_v<Held, PropertyOrientation>) {
                return PropertyOrientation{.roll_pitch_yaw_radians =
                                               *held.roll_pitch_yaw_radians +
                                               Eigen::Vector3d(0.1, 0.2, 0.3)};
            } else {
                Fail("a name is not written here");
            }
        },
        value);
}

// Writing each editable property changes the member of its name and nothing
// else. Since the reads above are shown to come from the member each property
// names, reading every property after a write shows which member the write
// reached. An element's name also changes the records that follow it; the
// structural editing verification covers those.
void VerifyPropertiesWriteTheirMembers(const VehicleProject& probe,
                                       std::span<const ExpectedElementKind> kinds) {
    VehicleProjectEditingSession session(probe, ORVD_TEST_DATA_ROOT);
    const std::map<PropertyKey, std::optional<PropertyValue>> original =
        ReadEveryProperty(probe, kinds);
    for (const ExpectedElementKind& kind : kinds) {
        for (const ExpectedProperty& property : kind.properties) {
            if (KindOfHeldValue(property.value) == PropertyValueKind::kElementName) {
                continue;
            }
            const ElementReference element{kind.kind, kind.element_name};
            const PropertyKey key{kind.kind, element.name, property.name};
            const std::string what = Describe(element) + " property '" + property.name + "'";
            const PropertyValue changed =
                ChangedValue(probe, {kind.kind, property.name}, *original.at(key));
            const auto written = session.SetSubjectProperty(element, property.name, changed);
            Require(
                written.has_value() && *written == PropertySubject{element},
                what + " was not written: " + (written.has_value() ? "" : written.error().reason));
            for (const auto& [read_key, read_value] : ReadEveryProperty(session.project(), kinds)) {
                if (read_key == key) {
                    Require(read_value.has_value() && SameValue(changed, *read_value),
                            what + " does not read back what was written");
                } else {
                    Require(SameReading(original.at(read_key), read_value),
                            "writing " + what + " changed property '" + std::get<2>(read_key) +
                                "' of '" + std::get<1>(read_key) + "'");
                }
            }
            session.Undo();
            Require(SameProject(probe, session.project()),
                    "undoing the write of " + what + " did not restore the probe");
        }
    }
}

void VerifyPropertySections() {
    const auto body = vehicle_project_editing::DescribeElementProperties(
        ElementKind::kRigidBody, vehicle_project::InitialStateReferenceFrame::kWorld);
    const auto section_of = [&](std::string_view name) {
        const auto field = std::ranges::find(body, name, &PropertyDescription::name);
        Require(field != body.end(), "missing body property " + std::string(name));
        return field->section;
    };
    const auto mass_section = section_of("mass_kilograms");
    const auto pose_section = section_of("initial_state.position_meters");
    Require(!body.front().section && mass_section && pose_section && mass_section != pose_section,
            "a rigid body must have separate mass and initial pose sections");
    constexpr std::string_view angular_velocity =
        "initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_"
        "second";
    const auto body_frame_section = section_of(angular_velocity);
    Require(body_frame_section && body_frame_section != pose_section,
            "angular velocity must have its own body frame section");
    for (const auto& description : std::span(body).subspan(1)) {
        const auto& section = description.name == angular_velocity             ? body_frame_section
                              : description.name.starts_with("initial_state.") ? pose_section
                                                                               : mass_section;
        Require(description.section == section && !section->en.empty() && !section->zh.empty(),
                "rigid body property is missing its bilingual section");
    }
    for (const ElementKind kind : vehicle_project::kElementKinds) {
        if (kind == ElementKind::kRigidBody) {
            continue;
        }
        for (const PropertyDescription& description :
             vehicle_project_editing::DescribeElementProperties(kind)) {
            const bool in_appearance =
                description.name == "appearance" || description.name == "color" ||
                description.name == "corner_radius_meters";
            Require(description.section.has_value() == in_appearance &&
                        (!in_appearance || (!description.section->en.empty() &&
                                            !description.section->zh.empty())),
                    "unexpected section for " + std::string(description.name));
        }
    }
    for (const vehicle_project_editing::ProjectSettings settings :
         vehicle_project_editing::kProjectSettings) {
        for (const PropertyDescription& description :
             vehicle_project_editing::DescribeSettingsProperties(settings)) {
            Require(!description.section.has_value(), "a settings property is in a section");
        }
    }
}

void VerifyTimeProperties() {
    VehicleProject probe = MakePropertyProbeProject();
    const forces::TimeValue motion = forces::TimeCurve{
        forces::TimeInterpolation::kNaturalCubic, {{-0.1, 2.0}, {0.10000000025, 3.0}}};
    probe.vehicle_definition.force_elements.revolute_spring_dampers.push_back(
        {.name = "drive", .joint_name = "probe_revolute_joint",
         .parameters = {.nominal_angle_radians = motion, .additional_torque_newton_meters = 4.0}});
    const auto readings = vehicle_project_editing::ReadSubjectProperties(
        probe, ElementReference{ElementKind::kRevoluteSpringDamper, "drive"});
    for (const std::string_view name : {"nominal_angle_radians", "additional_torque_newton_meters"}) {
        const auto found = std::ranges::find_if(readings, [&](const auto& reading) {
            return reading.description.name == name;
        });
        const bool angle = name == "nominal_angle_radians";
        Require(found != readings.end() && found->description.editable && found->value &&
                    found->description.value_kind == PropertyValueKind::kTimeValue &&
                    KindOfHeldValue(*found->value) == PropertyValueKind::kTimeValue &&
                    found->description.derivative_title.has_value() == angle &&
                    std::get<forces::TimeValue>(*found->value) == (angle ? motion : forces::TimeValue{4.0}),
                "a time property lost its type, value or derivative title");
    }
}

void VerifyPropertyDescriptions() {
    const VehicleProject probe = MakePropertyProbeProject();
    const std::vector<ExpectedElementKind> kinds = ExpectedProbeProperties(probe);
    VerifyPropertiesReadTheirMembers(probe, kinds);
    VerifyAbsentValues(probe);
    VerifyReadingsStateWhatEditsAccept(probe, kinds);
    VerifyElementLookup(probe);
    VerifyPropertiesWriteTheirMembers(probe, kinds);
}

// --- Editing the bundled vehicles ------------------------------------------

const ElementReference kPrimarySuspension{ElementKind::kTranslationalSpringDamper,
                                          "front_leading_left_primary_suspension"};

std::size_t PrimarySuspensionIndex(const configuration::VehicleDefinition& vehicle) {
    const auto found = std::ranges::find(
        vehicle.force_elements.translational_spring_dampers, kPrimarySuspension.name,
        &configuration::VehicleTranslationalSpringDamperDefinition::name);
    Require(found != vehicle.force_elements.translational_spring_dampers.end(),
            "GZ18 has no '" + kPrimarySuspension.name + "'");
    return static_cast<std::size_t>(found -
                                    vehicle.force_elements.translational_spring_dampers.begin());
}

void VerifyPrimarySuspensionEdit(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProject(gz18), ORVD_TEST_DATA_ROOT);
    const configuration::VehicleDefinition original =
        vehicle_project::GenerateVehicleDefinition(session.project());
    const std::size_t suspension = PrimarySuspensionIndex(original);
    const Eigen::Vector3d original_stiffness =
        original.force_elements.translational_spring_dampers[suspension]
            .parameters.stiffness_newtons_per_meter;
    const Eigen::Vector3d edited_stiffness = original_stiffness + Eigen::Vector3d(0.0, 0.0, 2.0e5);

    const std::uint64_t opened_revision = session.revision();
    Require(
        session
            .SetSubjectProperty(kPrimarySuspension, "stiffness_newtons_per_meter", edited_stiffness)
            .has_value(),
        "the GZ18 primary suspension stiffness edit was refused");
    const std::uint64_t edited_revision = session.revision();
    const configuration::VehicleDefinition edited =
        vehicle_project::GenerateVehicleDefinition(session.project());
    configuration::VehicleDefinition edited_with_original_stiffness = edited;
    edited_with_original_stiffness.force_elements.translational_spring_dampers[suspension]
        .parameters.stiffness_newtons_per_meter = original_stiffness;
    Require(edited.force_elements.translational_spring_dampers[suspension]
                        .parameters.stiffness_newtons_per_meter == edited_stiffness &&
                Same(original, edited_with_original_stiffness),
            "the generated definition does not differ from the original in exactly the edited "
            "stiffness");
    Require(edited_revision > opened_revision && session.can_undo() && !session.can_redo(),
            "the edit did not start a new revision with one step to undo");

    session.Undo();
    const std::uint64_t undone_revision = session.revision();
    Require(Same(original, vehicle_project::GenerateVehicleDefinition(session.project())),
            "undoing the edit did not restore the original definition");
    Require(undone_revision > edited_revision && !session.can_undo() && session.can_redo(),
            "undoing did not start a new revision with one step to redo");

    session.Redo();
    const std::uint64_t redone_revision = session.revision();
    Require(Same(edited, vehicle_project::GenerateVehicleDefinition(session.project())),
            "redoing the edit did not re-apply it");
    Require(redone_revision > undone_revision && session.can_undo() && !session.can_redo(),
            "redoing did not start a new revision with one step to undo");

    // A new edit after an undo replaces what could have been redone.
    session.Undo();
    Require(session
                .SetSubjectProperty(kPrimarySuspension, "damping_newton_seconds_per_meter",
                                    Eigen::Vector3d(1.0e3, 2.0e3, 3.0e4))
                .has_value(),
            "the GZ18 primary suspension damping edit was refused");
    Require(session.revision() > redone_revision && session.can_undo() && !session.can_redo(),
            "an edit after an undo left a step to redo");
    bool redo_refused = false;
    try {
        session.Redo();
    } catch (const std::logic_error&) {
        redo_refused = true;
    }
    Require(redo_refused, "redoing with an empty redo history was not refused");
}

void VerifyEditRefusals(const ReferenceVehicle& gz18) {
    const VehicleProject project = PlacedProject(gz18);
    VehicleProjectEditingSession session(project, ORVD_TEST_DATA_ROOT);
    // One accepted edit first, so that the history holds a step a refusal
    // could disturb.
    Require(session
                .SetSubjectProperty(kPrimarySuspension, "damping_newton_seconds_per_meter",
                                    Eigen::Vector3d(1.0e3, 2.0e3, 3.0e4))
                .has_value(),
            "the GZ18 primary suspension damping edit was refused");
    const VehicleProject edited = session.project();
    const std::uint64_t edited_revision = session.revision();

    struct RefusedEdit {
        std::string what;
        ElementReference element;
        std::string property_name;
        PropertyValue value;
    };
    const double not_a_number = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    const std::vector<RefusedEdit> refused_edits = {
        {"an edit of an element the project does not contain",
         {ElementKind::kTranslationalSpringDamper, "absent_suspension"},
         "stiffness_newtons_per_meter",
         Eigen::Vector3d(0.0, 0.0, 1.0e6)},
        {"an edit of a property the kind does not have", kPrimarySuspension, "stiffness",
         Eigen::Vector3d(0.0, 0.0, 1.0e6)},
        {"an edit of a rotation with an angle that is not finite",
         {ElementKind::kFixedFrame, gz18.definition.fixed_frames.front().name},
         "rotation_in_body_frame",
         PropertyOrientation{.roll_pitch_yaw_radians = Eigen::Vector3d(0.0, not_a_number, 0.0)}},
        {"an edit of a rotation given by its matrix",
         {ElementKind::kContactCarrier,
          gz18.contact_record.declaration.carriers.front().carrier_name},
         "rotation_body_from_nonspinning_wheel_profile",
         PropertyOrientation{.matrix = Eigen::Matrix3d::Identity()}},
        {"an edit of a rotation giving its matrix beside its angles",
         {ElementKind::kFixedFrame, gz18.definition.fixed_frames.front().name},
         "rotation_in_body_frame",
         PropertyOrientation{.roll_pitch_yaw_radians = Eigen::Vector3d::Zero(),
                             .matrix = Eigen::Matrix3d::Identity()}},
        {"an edit with a value of the wrong kind", kPrimarySuspension,
         "stiffness_newtons_per_meter", 1.0e6},
        {"an edit with a number that is not finite",
         {ElementKind::kRigidBody, "carbody"},
         "mass_kilograms",
         not_a_number},
        {"an edit with a 3-vector component that is not finite", kPrimarySuspension,
         "stiffness_newtons_per_meter", Eigen::Vector3d(0.0, 0.0, infinity)},
        {"an edit with a curve point that is not finite",
         {ElementKind::kSaturatedPiecewiseLinearDamper,
          gz18.definition.force_elements.saturated_piecewise_linear_dampers.front().name},
         "curve",
         SaturatedPiecewiseLinearDamperCurve{
             {.relative_velocity_meters_per_second = 0.0, .force_newtons = 0.0},
             {.relative_velocity_meters_per_second = not_a_number, .force_newtons = 1.0}}},
        {"giving independent coordinates to an attached body",
         {ElementKind::kRigidBody, "front_leading_left_axlebox_carrier"},
         "initial_state.position_meters",
         Eigen::Vector3d(1, 0, 0)},
    };
    for (const RefusedEdit& edit : refused_edits) {
        const auto outcome =
            session.SetSubjectProperty(edit.element, edit.property_name, edit.value);
        Require(!outcome.has_value(), edit.what + " was accepted");
        const SubjectEditRefusal& refusal = outcome.error();
        Require(refusal.subject == PropertySubject{edit.element} &&
                    refusal.property_name == edit.property_name && !refusal.reason.empty(),
                edit.what + " was refused without naming its element and property and saying why");
        Require(SameProject(edited, session.project()) && session.revision() == edited_revision &&
                    session.can_undo() && !session.can_redo(),
                edit.what + " changed the project, its history or its revision");
    }
    // The history still holds exactly the one accepted edit.
    session.Undo();
    Require(SameProject(project, session.project()) && !session.can_undo(),
            "after the refusals, undoing did not return to the opened project in one step");
}

// --- Checking ----------------------------------------------------------------

void VerifyReferenceVehicleChecks(const ReferenceVehicle& reference) {
    const std::string& vehicle_name = reference.definition.vehicle_name;
    VehicleProjectEditingSession session(PlacedProject(reference), ORVD_TEST_DATA_ROOT);
    const MechanicalCheckReport report = session.CheckMechanics();
    Require(report.refusals.empty(),
            vehicle_name + " did not pass the mechanical check: " +
                (report.refusals.empty() ? "" : report.refusals.front().reason));
    Require(
        !report.coverage_statements.empty() &&
            std::ranges::none_of(report.coverage_statements,
                                 [](const std::string& statement) { return statement.empty(); }),
        vehicle_name + ": the check does not say what it covered");
    Require(
        session.preview().has_value() && session.preview()->project_revision == session.revision(),
        vehicle_name + ": the passing check left no preview of the current revision");

    VehicleProject with_contact_record = PlacedProjectWithContact(reference);
    VehicleProjectEditingSession contact_session(with_contact_record, ORVD_TEST_DATA_ROOT);
    const MechanicalCheckReport contact_report = contact_session.CheckMechanics();
    Require(contact_report.refusals.empty(),
            vehicle_name + ": the contact declaration was refused");
}

void VerifyRefusedAssemblyKeepsOlderPreview(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProject(gz18), ORVD_TEST_DATA_ROOT);
    Require(session.CheckMechanics().refusals.empty(), "GZ18 did not pass the mechanical check");
    const std::uint64_t checked_revision = session.revision();

    // The force plan requires a passive element's stiffness to be finite and
    // non-negative; the edit does not judge that.
    Require(session
                .SetSubjectProperty(kPrimarySuspension, "stiffness_newtons_per_meter",
                                    Eigen::Vector3d(0.0, 0.0, -1.4e6))
                .has_value(),
            "a negative stiffness was refused by the edit, which must leave plausibility to "
            "checking");
    std::string assembly_refusal;
    try {
        (void)configuration::AssembleVehicleSystem(
            vehicle_project::GenerateVehicleDefinition(session.project()),
            *session.project().gravitational_acceleration_meters_per_second_squared);
    } catch (const std::exception& error) {
        assembly_refusal = error.what();
    }
    Require(!assembly_refusal.empty(),
            "the mechanical assembly accepted a negative primary suspension stiffness");

    const MechanicalCheckReport report = session.CheckMechanics();
    RequireCheckRefusal(report, "stiffness has a negative component", kPrimarySuspension);
    Require(report.refusals.front().reason == assembly_refusal,
            "the refused assembly is not reported with exactly its own message");
    Require(session.preview().has_value() &&
                session.preview()->project_revision == checked_revision &&
                checked_revision < session.revision(),
            "after the refused check, the earlier preview is gone or not marked as older");
}

void VerifyContactDeclarationRefusalKeepsOlderPreview(const ReferenceVehicle& reference) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), ORVD_TEST_DATA_ROOT);
    Require(session.CheckMechanics().refusals.empty(),
            "the reference vehicle did not pass the check with its contact declaration");
    const std::uint64_t checked_revision = session.revision();

    const auto& interface = reference.contact_record.declaration.interfaces.front();
    const std::string& joint_name = *interface.independent_wheel_revolute_joint_name;
    const ElementReference wheel_joint{ElementKind::kRevoluteJoint, joint_name};
    const auto joint = std::ranges::find(reference.definition.revolute_joints, joint_name,
                                         &configuration::VehicleRevoluteJointDefinition::name);
    Require(joint != reference.definition.revolute_joints.end(),
            "the reference contact interface has no revolute joint");
    const Eigen::Vector3d reversed_axis = -joint->axis_in_parent_frame;
    Require(
        session.SetSubjectProperty(wheel_joint, "axis_in_parent_frame", reversed_axis).has_value(),
        "a wheel-axis edit was refused before checking its contact declaration");

    const MechanicalCheckReport report = session.CheckMechanics();
    RequireCheckRefusal(report, "must have unit axis -R_BP * e_y", wheel_joint,
                        "axis_in_parent_frame");
    Require(session.preview().has_value() &&
                session.preview()->project_revision == checked_revision &&
                checked_revision < session.revision(),
            "after a refused contact check, the earlier preview is gone or not marked as older");

    session.Undo();
    Require(session.CheckMechanics().refusals.empty() && session.preview().has_value() &&
                session.preview()->project_revision == session.revision(),
            "restoring the wheel axis did not restore a passing contact check and current preview");

    const auto& frames = reference.definition.fixed_frames;
    const auto mount = std::ranges::find(frames, joint->parent_frame_name,
                                         &configuration::VehicleFixedFrameDefinition::body_name);
    Require(mount != frames.end(), "the wheel carrier has no mounting frame");
    Require(session
                .SetSubjectProperty(wheel_joint, "parent_frame_name",
                                    ReferencedElementName{mount->name})
                .has_value(),
            "a wheel mounting frame was refused before checking the contact declaration");
    RequireCheckRefusal(session.CheckMechanics(), "directly to wheel body frame", wheel_joint);
}

void VerifyCheckLocations(const ReferenceVehicle& gz18) {
    const VehicleProject reference = PlacedProjectWithContact(gz18);
    const auto check = [&](const std::string& reason_fragment, auto change,
                           const std::optional<PropertySubject>& subject,
                           const std::optional<std::string>& property = std::nullopt) {
        VehicleProject project = reference;
        change(project);
        VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
        RequireCheckRefusal(session.CheckMechanics(), reason_fragment, subject, property);
    };
    const auto& vehicle = reference.vehicle_definition;
    const ElementReference free_body{ElementKind::kRigidBody,
                                     reference.initial_state.free_bodies.back().body_name};
    const auto free_body_record = [&](VehicleProject& project) -> auto& {
        using Bodies = vehicle_project::ElementKindRecords<ElementKind::kRigidBody>;
        return *vehicle_project::FindElementRecord<Bodies>(project, free_body.name);
    };
    check(
        "must have finite positive mass",
        [&](VehicleProject& project) { free_body_record(project).mass_kilograms = 0; }, free_body,
        "mass_kilograms");
    check(
        "finite positive moments of inertia",
        [&](VehicleProject& project) {
            free_body_record(project)
                .inertia_moments_about_center_of_mass_kilogram_square_meters.setZero();
        },
        free_body, "inertia_moments_about_center_of_mass_kilogram_square_meters");
    check(
        "centre-of-mass inertia tensor that is not positive definite",
        [&](VehicleProject& project) {
            auto& body = free_body_record(project);
            body.inertia_moments_about_center_of_mass_kilogram_square_meters.setOnes();
            body.inertia_products_about_center_of_mass_kilogram_square_meters = {2.0, 0.0, 0.0};
        },
        free_body, "inertia_products_about_center_of_mass_kilogram_square_meters");
    check(
        "names 'missing_body', which this description never declares",
        [](VehicleProject& project) {
            project.vehicle_definition.fixed_frames.front().body_name = "missing_body";
        },
        ElementReference{ElementKind::kFixedFrame, vehicle.fixed_frames.front().name}, "body_name");
    check(
        "names 'missing_frame', which this description never declares",
        [](VehicleProject& project) {
            project.vehicle_definition.weld_joints.front().parent_frame_name = "missing_frame";
        },
        ElementReference{ElementKind::kWeldJoint, vehicle.weld_joints.front().name},
        "parent_frame_name");
    check(
        "another one closes a loop",
        [](VehicleProject& project) {
            auto joint = project.vehicle_definition.weld_joints.front();
            joint.name = "closing_weld";
            project.vehicle_definition.weld_joints.push_back(joint);
        },
        ElementReference{ElementKind::kWeldJoint, "closing_weld"});

    const auto& declaration = reference.contact_record->definition.declaration;
    const auto& carriers = declaration.carriers;
    const ElementReference first_carrier{ElementKind::kContactCarrier, carriers[0].carrier_name};
    const ElementReference second_carrier{ElementKind::kContactCarrier, carriers[1].carrier_name};
    check(
        "orthonormal non-spinning profile basis",
        [](VehicleProject& project) {
            project.contact_record->definition.declaration.carriers.front()
                .rotation_body_from_nonspinning_wheel_profile.setZero();
        },
        first_carrier);
    check(
        "requires one left and one right interface",
        [](VehicleProject& project) {
            project.contact_record->definition.declaration.interfaces.pop_back();
        },
        ElementReference{ElementKind::kContactCarrier, declaration.interfaces.back().carrier_name});
    const auto attached_body =
        std::ranges::find(vehicle.rigid_bodies, false,
                          &configuration::VehicleRigidBodyDefinition::moves_freely_in_world);
    Require(attached_body != vehicle.rigid_bodies.end(),
            "the reference vehicle has no attached body");
    check(
        "is not a free body in the mechanical definition",
        [&](VehicleProject& project) {
            project.contact_record->definition.declaration.carriers[0].body_name =
                attached_body->name;
        },
        first_carrier, "body_name");
    check(
        "wheel_pair_station_reference_body_names repeats",
        [](VehicleProject& project) {
            auto& records = project.contact_record->definition.declaration.carriers;
            records[1].body_name = records[0].body_name;
        },
        second_carrier, "body_name");

    for (double gravity : {0.0, -1.0}) {
        check(
            "the magnitude must be finite and positive",
            [gravity](VehicleProject& project) {
                project.gravitational_acceleration_meters_per_second_squared = gravity;
            },
            std::nullopt);
    }
    check(
        "must be a unit quaternion",
        [](VehicleProject& project) {
            project.initial_state.free_bodies.back().rotation_reference_from_body.w() = 2.0;
        },
        free_body, "initial_state.rotation_reference_from_body");
    check(
        "position_meters must be finite",
        [](VehicleProject& project) {
            project.initial_state.free_bodies.back().position_meters.y() =
                std::numeric_limits<double>::quiet_NaN();
        },
        free_body, "initial_state.position_meters");

    for (const auto& name : {std::string("missing_initial_owner"), attached_body->name}) {
        check(
            "['" + name + "'] names no rigid body with an independent initial record",
            [&](VehicleProject& project) {
                auto record = project.initial_state.free_bodies.back();
                record.body_name = name;
                project.initial_state.free_bodies.push_back(std::move(record));
            },
            ElementReference{ElementKind::kRigidBody, name}, "initial_state.free_bodies");
    }
    check(
        "free_bodies repeats '" + free_body.name + "'",
        [](VehicleProject& project) {
            auto& records = project.initial_state.free_bodies;
            records.push_back(records.back());
        },
        free_body, "initial_state.free_bodies");
    check(
        "free_bodies omits '" + free_body.name + "'",
        [](VehicleProject& project) { project.initial_state.free_bodies.pop_back(); },
        free_body, "initial_state.free_bodies");
    check(
        "repeats the group name 'group'",
        [](VehicleProject& project) {
            project.element_groups = {{.name = "group"}, {.name = "group"}};
        },
        std::nullopt);
    check(
        "an element belongs to at most one group",
        [&](VehicleProject& project) {
            project.element_groups = {{.name = "group", .members = {free_body, free_body}}};
        },
        std::nullopt);
}

// What a vehicle file's declaration rules refuse, and a project without a
// gravity, are refused by the check before any assembly: the refusal names
// the place, the check does not throw and leaves no preview, and the
// assembly is not attempted, so a negative stiffness it would refuse as well
// goes unreported.
void VerifyCheckRefusesBeforeAssembly(const ReferenceVehicle& gz18) {
    const auto require_refused_before_assembly = [](VehicleProject project,
                                                    const std::string& reason_fragment,
                                                    const std::optional<PropertySubject>& subject,
                                                    const std::optional<std::string>& property =
                                                        std::nullopt) {
        project.vehicle_definition.force_elements.translational_spring_dampers.at(1)
            .parameters.stiffness_newtons_per_meter = Eigen::Vector3d(0.0, 0.0, -1.4e6);
        VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
        RequireCheckRefusal(session.CheckMechanics(), reason_fragment, subject, property);
        Require(!session.preview().has_value(),
                "the check computed a preview after '" + reason_fragment + "'");
    };

    VehicleProject missing_frame = PlacedProject(gz18);
    auto& spring =
        missing_frame.vehicle_definition.force_elements.translational_spring_dampers.front();
    spring.opposite_frame_name = "undeclared_frame";
    require_refused_before_assembly(
        missing_frame,
        "$.model.vehicle_definition.force_elements[0].opposite_frame_name "
        "names 'undeclared_frame', which this description never declares",
        ElementReference{ElementKind::kTranslationalSpringDamper, spring.name},
        "opposite_frame_name");

    VehicleProject unnamed = PlacedProject(gz18);
    unnamed.vehicle_definition.vehicle_name.clear();
    require_refused_before_assembly(unnamed, "vehicle_name must be a non-empty string",
                                    std::nullopt);

    VehicleProject spaced_identifier = PlacedProject(gz18);
    spaced_identifier.vehicle_definition.mechanical_definition_identifier = "gz18 edited";
    require_refused_before_assembly(
        spaced_identifier,
        "mechanical definition identifier 'gz18 edited' containing a character outside",
        std::nullopt);

    VehicleProject without_gravity = PlacedProject(gz18);
    without_gravity.gravitational_acceleration_meters_per_second_squared.reset();
    require_refused_before_assembly(
        without_gravity, "the project states no gravitational acceleration",
        ProjectSettings::kGravity, "gravitational_acceleration_meters_per_second_squared");
}

// --- Preview -------------------------------------------------------------------

// Every free body moved sideways and down by an amount of its own and turned
// about all three axes, so that no pose is left-right symmetric and no
// two bodies are placed alike.
VehicleProject AsymmetricallyPlacedProject(const ReferenceVehicle& reference) {
    VehicleProject project = PlacedProjectWithContact(reference);
    double step = 0.0;
    for (FreeBodyInitialState& pose : project.initial_state.free_bodies) {
        step += 1.0;
        pose.position_meters.y() += 0.013 * step;
        pose.position_meters.z() -= 0.007 * step;
        pose.rotation_reference_from_body =
            Eigen::AngleAxisd(0.004 * step, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(-0.003 * step, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(0.005 * step, Eigen::Vector3d::UnitX()) *
            pose.rotation_reference_from_body;
    }
    return project;
}

double GeodesicAngle(const Eigen::Matrix3d& first, const Eigen::Matrix3d& second) {
    return Eigen::AngleAxisd(first.transpose() * second).angle();
}

const RigidBodyDrawing& DrawnBody(const VehicleProjectPreview& preview,
                                  const std::string& body_name) {
    const auto drawn =
        std::ranges::find(preview.rigid_bodies, body_name, &RigidBodyDrawing::body_name);
    Require(drawn != preview.rigid_bodies.end(), "body '" + body_name + "' is not drawn");
    return *drawn;
}

// A frame as the vehicle definition states it: the body carrying it and its
// pose in that body. A body's own name names the body's frame.
struct FrameOnBody {
    std::string body_name;
    Eigen::Vector3d position_in_body_frame_meters;
    Eigen::Matrix3d rotation_body_from_frame;
};

FrameOnBody LocateFrame(const configuration::VehicleDefinition& vehicle,
                        const std::string& frame_name) {
    const auto fixed_frame = std::ranges::find(vehicle.fixed_frames, frame_name,
                                               &configuration::VehicleFixedFrameDefinition::name);
    if (fixed_frame == vehicle.fixed_frames.end()) {
        return {frame_name, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()};
    }
    return {fixed_frame->body_name, fixed_frame->position_in_body_frame_meters,
            fixed_frame->rotation_in_body_frame};
}

// Where a frame's origin is when its body's drawn pose carries it.
Eigen::Vector3d FrameOriginFromBodyPose(const VehicleProjectPreview& preview,
                                        const configuration::VehicleDefinition& vehicle,
                                        const std::string& frame_name) {
    const FrameOnBody frame = LocateFrame(vehicle, frame_name);
    const RigidBodyDrawing& body = DrawnBody(preview, frame.body_name);
    return body.origin_in_drawing_frame_meters +
           body.rotation_drawing_from_body * frame.position_in_body_frame_meters;
}

Eigen::Matrix3d FrameRotationFromBodyPose(const VehicleProjectPreview& preview,
                                          const configuration::VehicleDefinition& vehicle,
                                          const std::string& frame_name) {
    const FrameOnBody frame = LocateFrame(vehicle, frame_name);
    return DrawnBody(preview, frame.body_name).rotation_drawing_from_body *
           frame.rotation_body_from_frame;
}

void RequireAtFrameOrigin(const Eigen::Vector3d& drawn, const VehicleProjectPreview& preview,
                          const configuration::VehicleDefinition& vehicle,
                          const std::string& frame_name, const std::string& what) {
    const double distance = (drawn - FrameOriginFromBodyPose(preview, vehicle, frame_name)).norm();
    Require(distance <= kCompositionToleranceMeters, what + " lies " + Scientific(distance) +
                                                         " m from where the pose of the body of '" +
                                                         frame_name + "' puts that frame's origin");
}

// The elements of a project of the kinds that have drawings, by kind and name:
// every element but the contact carriers.
std::multiset<std::pair<ElementKind, std::string>> ElementsOfDrawnKinds(
    const VehicleProject& project) {
    const configuration::VehicleDefinition& vehicle = project.vehicle_definition;
    std::multiset<std::pair<ElementKind, std::string>> elements;
    const auto add = [&elements](ElementKind kind, const auto& records) {
        for (const auto& record : records) {
            elements.emplace(kind, record.name);
        }
    };
    add(ElementKind::kRigidBody, vehicle.rigid_bodies);
    add(ElementKind::kFixedFrame, vehicle.fixed_frames);
    add(ElementKind::kRevoluteJoint, vehicle.revolute_joints);
    add(ElementKind::kBallRpyJoint, vehicle.ball_rpy_joints);
    add(ElementKind::kWeldJoint, vehicle.weld_joints);
    add(ElementKind::kTranslationalSpringDamper,
        vehicle.force_elements.translational_spring_dampers);
    add(ElementKind::kRollSpringDamperCouple, vehicle.force_elements.roll_spring_damper_couples);
    add(ElementKind::kSeriesSpringViscousDamper,
        vehicle.force_elements.series_spring_viscous_dampers);
    add(ElementKind::kPointToPointSeriesSpringBilinearDamper,
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers);
    add(ElementKind::kSaturatedPiecewiseLinearDamper,
        vehicle.force_elements.saturated_piecewise_linear_dampers);
    add(ElementKind::kReferenceFrameLinearBushing,
        vehicle.force_elements.reference_frame_linear_bushings);
    add(ElementKind::kPointToPointLinearSpringDamper,
        vehicle.force_elements.point_to_point_linear_spring_dampers);
    add(ElementKind::kPointToPointHystereticSpring,
        vehicle.force_elements.point_to_point_hysteretic_springs);
    if (project.contact_record.has_value()) {
        for (const configuration::VehicleContactInterfaceDeclaration& interface :
             project.contact_record->definition.declaration.interfaces) {
            elements.emplace(ElementKind::kContactInterface, interface.interface_name);
        }
    }
    return elements;
}

// Each element of a drawn kind appears once.
void RequireEveryElementAccountedFor(const VehicleProjectPreview& preview,
                                     const VehicleProject& project) {
    std::multiset<std::pair<ElementKind, std::string>> accounted;
    for (const auto& body : preview.rigid_bodies) {
        accounted.emplace(ElementKind::kRigidBody, body.body_name);
    }
    for (const auto& frame : preview.fixed_frames) {
        accounted.emplace(ElementKind::kFixedFrame, frame.frame_name);
    }
    for (const auto& joint : preview.revolute_joints) {
        accounted.emplace(ElementKind::kRevoluteJoint, joint.joint_name);
    }
    for (const auto& joint : preview.ball_rpy_joints) {
        accounted.emplace(ElementKind::kBallRpyJoint, joint.joint_name);
    }
    for (const auto& joint : preview.weld_joints) {
        accounted.emplace(ElementKind::kWeldJoint, joint.joint_name);
    }
    for (const auto& element : preview.force_elements) {
        accounted.emplace(element.element.kind, element.element.name);
    }
    for (const WheelDrawing& wheel : preview.wheels) {
        accounted.emplace(ElementKind::kContactInterface, wheel.interface_name);
    }
    Require(accounted == ElementsOfDrawnKinds(project),
            project.vehicle_definition.vehicle_name +
                ": the preview does not draw every element exactly once");
}

// Everything the preview draws on a body is where the body's drawn pose
// carries it: fixed frames, both ends of every force element, and the origins
// each joint keeps together. A revolute joint's axis is its parent-frame axis.
void RequireDrawnWhereTheirBodiesCarryThem(const VehicleProjectPreview& preview,
                                           const configuration::VehicleDefinition& vehicle) {
    const std::string& vehicle_name = vehicle.vehicle_name;
    for (const auto& frame : preview.fixed_frames) {
        const std::string what = vehicle_name + ": frame '" + frame.frame_name + "'";
        RequireAtFrameOrigin(frame.origin_in_drawing_frame_meters, preview, vehicle,
                             frame.frame_name, what);
        Require(GeodesicAngle(frame.rotation_drawing_from_frame,
                              FrameRotationFromBodyPose(preview, vehicle, frame.frame_name)) <=
                    kCompositionToleranceRadians,
                what + " is not turned as its body's pose turns it");
    }

    const auto require_force_element_ends = [&](ElementKind kind, const auto& elements) {
        for (const auto& element : elements) {
            const auto drawing = std::ranges::find_if(
                preview.force_elements,
                [&](const vehicle_project_editing::ForceElementDrawing& candidate) {
                    return candidate.element.kind == kind && candidate.element.name == element.name;
                });
            const std::string what = vehicle_name + ": force element '" + element.name + "'";
            RequireAtFrameOrigin(drawing->reference_end_in_drawing_frame_meters, preview, vehicle,
                                 element.reference_frame_name, what + " reference end");
            RequireAtFrameOrigin(drawing->opposite_end_in_drawing_frame_meters, preview, vehicle,
                                 element.opposite_frame_name, what + " opposite end");
        }
    };
    require_force_element_ends(ElementKind::kTranslationalSpringDamper,
                               vehicle.force_elements.translational_spring_dampers);
    require_force_element_ends(ElementKind::kRollSpringDamperCouple,
                               vehicle.force_elements.roll_spring_damper_couples);
    require_force_element_ends(ElementKind::kSeriesSpringViscousDamper,
                               vehicle.force_elements.series_spring_viscous_dampers);
    require_force_element_ends(
        ElementKind::kPointToPointSeriesSpringBilinearDamper,
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers);
    require_force_element_ends(ElementKind::kSaturatedPiecewiseLinearDamper,
                               vehicle.force_elements.saturated_piecewise_linear_dampers);
    require_force_element_ends(ElementKind::kReferenceFrameLinearBushing,
                               vehicle.force_elements.reference_frame_linear_bushings);
    require_force_element_ends(ElementKind::kPointToPointLinearSpringDamper,
                               vehicle.force_elements.point_to_point_linear_spring_dampers);
    require_force_element_ends(ElementKind::kPointToPointHystereticSpring,
                               vehicle.force_elements.point_to_point_hysteretic_springs);

    // A joint is drawn at its parent frame's origin; its child frame's origin,
    // carried by the other body, must coincide with it.
    const auto require_joint_location = [&](const auto& joints, const std::string& joint_name,
                                            const Eigen::Vector3d& location) {
        RequireAtFrameOrigin(location, preview, vehicle, Named(joints, joint_name).child_frame_name,
                             vehicle_name + ": joint '" + joint_name + "'");
    };
    for (const auto& drawing : preview.revolute_joints) {
        require_joint_location(vehicle.revolute_joints, drawing.joint_name,
                               drawing.location_in_drawing_frame_meters);
        const configuration::VehicleRevoluteJointDefinition& joint =
            Named(vehicle.revolute_joints, drawing.joint_name);
        const Eigen::Vector3d axis_in_parent_frame =
            FrameRotationFromBodyPose(preview, vehicle, joint.parent_frame_name).transpose() *
            drawing.axis_in_drawing_frame;
        Require((axis_in_parent_frame - joint.axis_in_parent_frame.normalized()).norm() <=
                    kCompositionToleranceRadians,
                vehicle_name + ": revolute joint '" + drawing.joint_name +
                    "' is not drawn about its unit axis in its parent frame");
    }
    for (const auto& drawing : preview.ball_rpy_joints) {
        require_joint_location(vehicle.ball_rpy_joints, drawing.joint_name,
                               drawing.location_in_drawing_frame_meters);
    }
    for (const auto& drawing : preview.weld_joints) {
        require_joint_location(vehicle.weld_joints, drawing.joint_name,
                               drawing.location_in_drawing_frame_meters);
    }
}

// The carrier `interface` names in `contact_record`.
const configuration::VehicleContactCarrierDeclaration& CarrierOf(
    const configuration::VehicleContactRecord& contact_record,
    const configuration::VehicleContactInterfaceDeclaration& interface) {
    const auto carrier =
        std::ranges::find(contact_record.declaration.carriers, interface.carrier_name,
                          &configuration::VehicleContactCarrierDeclaration::carrier_name);
    Require(carrier != contact_record.declaration.carriers.end(),
            "contact interface '" + interface.interface_name + "' names no declared carrier");
    return *carrier;
}

// Each drawn wheel is the wheel of a contact interface of the project's
// contact record: it turns with the interface's wheel body, carries the
// record's nominal rolling radius, has a unit outward spin axis, and its datum
// lies the record's lateral datum magnitude along that axis from the drawn
// origin of its carrier's body.
void RequireWheelsOnTheirCarriers(const VehicleProjectPreview& preview,
                                  const VehicleProject& project) {
    const std::string& vehicle_name = project.vehicle_definition.vehicle_name;
    const configuration::VehicleContactRecord& contact_record = project.contact_record->definition;
    for (const WheelDrawing& wheel : preview.wheels) {
        const std::string what = vehicle_name + ": the wheel of '" + wheel.interface_name + "'";
        const auto interface =
            std::ranges::find(contact_record.declaration.interfaces, wheel.interface_name,
                              &configuration::VehicleContactInterfaceDeclaration::interface_name);
        Require(interface != contact_record.declaration.interfaces.end(),
                what + " belongs to no contact interface");
        Require(wheel.wheel_body_name == interface->wheel_body_name,
                what + " does not turn with the interface's wheel body");
        Require(wheel.nominal_rolling_radius_meters ==
                    contact_record.wheel.nominal_rolling_radius_meters,
                what + " does not carry the record's nominal rolling radius");
        const Eigen::Vector3d& outward_axis = wheel.outward_spin_axis_in_drawing_frame;
        Require(std::abs(outward_axis.norm() - 1.0) <= kCompositionToleranceRadians,
                what + " has an outward spin axis that is not a unit vector");
        const Eigen::Vector3d& carrier_origin =
            DrawnBody(preview, CarrierOf(contact_record, *interface).body_name)
                .origin_in_drawing_frame_meters;
        const double distance =
            (wheel.datum_in_drawing_frame_meters -
             (carrier_origin +
              contact_record.wheel.wheel_lateral_datum_magnitude_meters * outward_axis))
                .norm();
        Require(distance <= kCompositionToleranceMeters,
                what + " lies " + Scientific(distance) +
                    " m from the lateral datum magnitude along its outward axis from its "
                    "carrier's origin");
    }
}

void VerifyPreviewPlacesWhatTheModelPlaces(const ReferenceVehicle& reference) {
    const configuration::VehicleDefinition& vehicle = reference.definition;
    const std::string& vehicle_name = vehicle.vehicle_name;
    VehicleProject project = AsymmetricallyPlacedProject(reference);
    VehicleProjectEditingSession session(project, ORVD_TEST_DATA_ROOT);
    // So far out of place, the wheels need more than SIMPACK's 2 mm of rail shift to carry their
    // loads, and a run is refused; the preview draws the stated poses all the same.
    const auto report = session.CheckMechanics();
    Require(!report.refusals.empty() &&
                std::ranges::all_of(report.refusals,
                                    [](const auto& refusal) {
                                        return refusal.reason.contains("do not reach the target");
                                    }) &&
                session.preview(),
            vehicle_name + " with asymmetric poses is not drawn, or refused for another reason");
    const VehicleProjectPreview& preview = *session.preview();
    RequireEveryElementAccountedFor(preview, project);

    RequireDrawnWhereTheirBodiesCarryThem(preview, vehicle);
    RequireWheelsOnTheirCarriers(preview, project);
}

// In the reference start-up poses every body stands nearly upright, so
// each wheel's outward spin axis points to its own side of the track: to the
// drawing frame's +y, the right, for a right wheel and to -y for a left one.
// That ties the wheel's side to the drawing frame through both body-frame
// conventions: GZ18's bodies have +y to the right and +z down, IRW's +y to the
// left and +z up. The wheels follow the contact declaration's interface order.
void VerifyWheelsPointToTheirSides(const ReferenceVehicle& reference) {
    const std::string& vehicle_name = reference.definition.vehicle_name;
    VehicleProject project = PlacedProjectWithContact(reference);
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    Require(session.CheckMechanics().refusals.empty(),
            vehicle_name + " did not pass the check with its contact record");
    const std::vector<WheelDrawing>& wheels = session.preview()->wheels;
    const auto& interfaces = reference.contact_record.declaration.interfaces;
    Require(wheels.size() == interfaces.size(),
            vehicle_name + ": with every free body placed, not every wheel is drawn");
    for (std::size_t index = 0; index < interfaces.size(); ++index) {
        const configuration::VehicleContactInterfaceDeclaration& interface = interfaces[index];
        Require(wheels[index].interface_name == interface.interface_name,
                vehicle_name + ": the wheels do not follow the contact declaration's order");
        const Eigen::Vector3d& outward_axis = wheels[index].outward_spin_axis_in_drawing_frame;
        const double toward_its_side = interface.side == wheel_rail_contact::WheelSide::kRight
                                           ? outward_axis.y()
                                           : -outward_axis.y();
        Require(toward_its_side > std::max(std::abs(outward_axis.x()), std::abs(outward_axis.z())),
                vehicle_name + ": the outward spin axis of '" + interface.interface_name +
                    "' does not point to its side of the track");
    }
}

// Compare the project with an independently assembled railway start from the public files.
void VerifyInitialPoseAgainstRailwayStartup(const ReferenceVehicle& reference,
                                            const configuration::TrackGeometryRecord& geometry,
                                            double station) {
    auto project = editing_verification::PlacedProjectWithContact(reference);
    project.track->geometry = geometry;
    auto startup = reference.startup_state;
    for (auto& body : startup.free_body_startup_states)
        body.track_station_meters += station;
    vehicle_project::ImportInitialState(project, startup);
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    const auto line = configuration::BuildTrackGeometry(geometry);
    editing_verification::RequireCheckPasses(session, reference.definition.vehicle_name);
    const auto system = configuration::AssembleVehicleSystem(
        reference.definition,
        reference.startup_state.gravitational_acceleration_meters_per_second_squared);
    const auto start = configuration::AssembleResolvedInitialContext(*system, startup, line);
    const auto [first, last] = std::ranges::minmax_element(
        startup.free_body_startup_states, {}, &configuration::FreeBodyStartupState::track_station_meters);
    const auto origin = line.EvaluateTrackFrame(
        (first->track_station_meters + last->track_station_meters) / 2).pose();
    const auto& drawn_frame = session.preview()->grid_frame.value();
    Require(drawn_frame.origin_in_inertial_meters() == origin.origin_in_inertial_meters() &&
                drawn_frame.rotation_inertial_from_track() == origin.rotation_inertial_from_track(),
            "the grid frame differs from the track frame at the midpoint of the free body stations");
    const auto multibody = system->system().GetMultibodyComponentView(
        start.context(), system->system().multibody_component());
    for (const auto& body : reference.definition.rigid_bodies) {
        const auto pose = system->model().CalcPoseInWorld(
            multibody.context(), system->model().GetRigidBodyByName(body.name));
        const auto& drawn = DrawnBody(*session.preview(), body.name);
        Require(drawn.origin_in_drawing_frame_meters == pose.translation() &&
                    drawn.rotation_drawing_from_body == pose.rotation(),
                body.name + ": the project pose differs from the railway start");
        Require(drawn.center_of_mass_in_drawing_frame_meters ==
                    pose.translation() + pose.rotation() * body.center_of_mass_in_body_frame_meters,
                body.name + ": the preview centre of mass differs from the railway start");
    }
}

// Read the published series directly so the field used as the reference does not depend on
// the configuration loader's interpretation of the manifest or its channel order.
configuration::TrackIrregularityData ReferenceSeries(const std::filesystem::path& manifest) {
    const auto record = nlohmann::json::parse(std::ifstream(manifest));
    configuration::TrackIrregularityData result{
        record.at("track_irregularity_identifier").get<std::string>()};
    const std::array keys{"lateral_series_identifier", "vertical_series_identifier",
                          "gauge_series_identifier", "roll_series_identifier"};
    for (std::size_t i = 0; i < keys.size(); ++i) {
        if (!record.contains(keys[i]))
            continue;
        const auto name = record.at(keys[i]).get<std::string>();
        const auto series = nlohmann::json::parse(
            std::ifstream(manifest.parent_path() / "series" / (name + ".json")));
        result.channels[i] = {
            name, series.at("track_station_meters").get<std::vector<double>>(),
            series.at(i == 3 ? "angle_radians" : "displacement_meters").get<std::vector<double>>()};
    }
    return result;
}

void VerifySpatialFieldDrawings(const ReferenceVehicle& vehicle,
                                const std::filesystem::path& root) {
    const auto project = editing_verification::PlacedProjectWithContact(vehicle);
    VehicleProjectEditingSession session(project, root);
    editing_verification::RequireCheckPasses(session, "nominal track");
    const auto nominal_assembly = session.checked_assembly();
    const auto& nominal_contact = *nominal_assembly->vehicle_system().wheel_rail_contact_force_plan();
    const std::array pages{ProjectSettings::kAlignment, ProjectSettings::kLevel,
                           ProjectSettings::kGaugeNarrowing, ProjectSettings::kTrackRoll};
    const auto same_bits = [](double a, double b) {
        return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
    };
    const auto compare = [&](const configuration::TrackIrregularityData& data,
                             const configuration::SpatialField& loaded) {
        const auto& [lateral, vertical, gauge, roll] = data.channels;
        using Field = wheel_rail_contact::TrackIrregularityField;
        const Field solver(lateral.stations, lateral.values, vertical.stations, vertical.values,
                           gauge.stations, gauge.values, roll.stations, roll.values);
        const std::array values{&Field::LateralDisplacementMeters,
                                &Field::VerticalDisplacementMeters, &Field::GaugeNarrowingMeters,
                                &Field::RollRadians};
        const std::array slopes{&Field::LateralSlopeMetersPerMeter,
                                &Field::VerticalSlopeMetersPerMeter,
                                &Field::GaugeSlopeMetersPerMeter, &Field::RollSlopeRadiansPerMeter};
        for (std::size_t i = 0; i < pages.size(); ++i) {
            const auto& grid = data.channels[i].stations;
            const auto verify_at = [&](double station) {
                Require(same_bits((loaded.*values[i])(station), (solver.*values[i])(station)) &&
                            same_bits((loaded.*slopes[i])(station), (solver.*slopes[i])(station)),
                        "loaded value or slope differs from the field built from the series");
            };
            for (std::size_t j = 0; j < grid.size(); ++j) {
                verify_at(grid[j]);
                if (j > 0)
                    verify_at(std::midpoint(grid[j - 1], grid[j]));
            }
            const std::array range =
                grid.empty() ? std::array{-1., 2.} : std::array{grid.front() - 1, grid.back() + 1};
            verify_at(range.front());
            verify_at(range.back());
            const auto plot = session.ReadPlot(pages[i], range, 133);
            const auto& points = plot.value().curves.front().points;
            for (const auto& [s, v] : points)
                Require(same_bits(v, (solver.*values[i])(s)),
                        "plotted spatial field differs from the solver");
            Require(points.front()[1] == 0 && points.back()[1] == 0,
                    "channel extends beyond its grid");
            Require(points.size() <= 133, "the spatial plot exceeded its requested sample count");
        }
        editing_verification::RequireCheckPasses(session, "irregular track");
        const auto& drawing = *session.preview();
        Require(drawing.section_frames.size() == 2,
                "expected independently placed left and right rails");
        const auto line = configuration::BuildTrackGeometry(project.track->geometry);
        for (std::size_t i = 0; i < 2; ++i) {
            const auto side = i == 0 ? wheel_rail_contact::WheelSide::kLeft
                                     : wheel_rail_contact::WheelSide::kRight;
            const auto& nominal = nominal_contact.pose_constants(side);
            const auto& frames = drawing.section_frames[i];
            for (const auto& frame : frames) {
                const auto station = frame.track_station_meters;
                const auto base = line.EvaluateTrackFrame(station).pose();
                const auto rail = wheel_rail_contact::PlaceRailSectionAtStation(
                    nominal, side,
                    station < line.start_track_station_meters() ||
                            station > line.end_track_station_meters()
                        ? nullptr
                        : &solver,
                    station);
                const Eigen::Vector3d origin =
                    base.origin_in_inertial_meters() +
                    base.rotation_inertial_from_track() * rail.OffsetInTrack();
                const auto rotation = rail.RotationIn(base.rotation_inertial_from_track());
                Require(
                    std::equal(origin.data(), origin.data() + 3, frame.origin.data(), same_bits) &&
                        std::equal(rotation.data(), rotation.data() + 9, frame.rotation.data(),
                                   same_bits),
                    "drawn rail pose differs from contact placement");
            }
        }
    };
    for (const auto& entry :
         std::filesystem::directory_iterator(configuration::TrackIrregularityLibrary(root))) {
        if (entry.path().extension() != ".json")
            continue;
        const auto id = entry.path().stem().string();
        session.SelectLibraryIrregularity(id);
        compare(ReferenceSeries(entry.path()),
                configuration::LoadTrackIrregularityFieldFromDataRoot(root, id));
    }
    configuration::TrackIrregularityData survey{"survey",
                                                {{{"right", {0, 2, 6}, {0.012, 0.004, -0.007}},
                                                  {"down", {-1, 1, 4}, {0.008, -0.002, 0.015}},
                                                  {"narrow", {1, 3}, {0.001, 0.007}},
                                                  {"tilt", {0, 5}, {0.005, -0.013}}}}};
    using configuration::DelimitedSeriesMapping;
    const auto imported = configuration::ImportDelimitedTrackIrregularity(
        "survey",
        {DelimitedSeriesMapping{"right.csv", "s,d\n0,0.012\n2,0.004\n6,-0.007", "s", "d"},
         DelimitedSeriesMapping{"down.tsv", "s\td\n-1\t0.008\n1\t-0.002\n4\t0.015", "s", "d"},
         DelimitedSeriesMapping{"narrow.csv", "s,d\n1,0.001\n3,0.007", "s", "d"},
         DelimitedSeriesMapping{"tilt.csv", "s,a\n0,0.005\n5,-0.013", "s", "a"}});
    session.ImportIrregularity(imported);
    compare(survey, imported.MakeField());
    // A narrow peak between plot pixels on a densely sampled survey must survive decimation.
    configuration::TrackIrregularityData dense{"dense_survey"};
    for (std::size_t i = 0; i < 2; ++i) {
        auto& channel = dense.channels[i];
        channel.identifier = i == 0 ? "right" : "down";
        for (int k = 0; k <= 8192; ++k) {
            const double station = k * 0.01;
            const double x = (station - 26.375) / 0.38;
            channel.stations.push_back(station);
            channel.values.push_back(i == 0 ? 0.008 * std::exp(-x * x) : 0);
        }
    }
    const auto field = dense.MakeField();
    session.ImportIrregularity(dense);
    for (std::size_t budget : {2, 3, 10}) {
        const auto plot = session.ReadPlot(pages.front(), std::array{0., 80.}, budget).value();
        const auto& points = plot.curves.front().points;
        Require(points.size() <= budget, "the dense survey exceeded the plot sample budget");
        if (budget > 2)
            Require(std::ranges::any_of(points, [](const auto& p) { return p[1] > 0.00799; }),
                    "a narrow survey peak was lost");
    }
    editing_verification::RequireCheckPasses(session, "dense survey");
    const auto& drawing = *session.preview();
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& frames = drawing.section_frames[i];
        Require(frames.size() < dense.channels.front().stations.size() / 10,
                "the dense survey was tessellated at sample density");
        const auto side =
            i == 0 ? wheel_rail_contact::WheelSide::kLeft : wheel_rail_contact::WheelSide::kRight;
        const auto& constants = nominal_contact.pose_constants(side);
        for (double station = 23.; station < 30.; station += 0.005) {
            const auto high = std::ranges::lower_bound(frames, station, {},
                                                       [](const auto& f) { return f.track_station_meters; });
            const auto& low = *std::prev(high);
            const double t = (station - low.track_station_meters) /
                             (high->track_station_meters - low.track_station_meters);
            const auto rail =
                wheel_rail_contact::PlaceRailSectionAtStation(constants, side, &field, station);
            for (const auto [y, z] : drawing.swept_sections[i]) {
                const Eigen::Vector3d p{0, y, z};
                const Eigen::Vector3d left = low.origin + low.rotation * p;
                const Eigen::Vector3d right = high->origin + high->rotation * p;
                const Eigen::Vector3d actual = Eigen::Vector3d(station, 0, 0) +
                                               rail.OffsetInTrack() +
                                               rail.RotationIn(Eigen::Matrix3d::Identity()) * p;
                Require((actual - (left + t * (right - left))).norm() <= 0.001,
                        "a drawn rail chord missed the survey by more than one millimetre");
            }
        }
    }
}

// Measure the displayed chords and mesh diagonals against points placed by the actual line.
void VerifyDrawnTrack(const ReferenceVehicle& vehicle,
                      const configuration::TrackGeometryRecord& record,
                      std::initializer_list<double> extra_stations = {}) {
    auto project = editing_verification::PlacedProjectWithContact(vehicle);
    project.track->geometry = record;
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    editing_verification::RequireCheckPasses(session, "track drawing");
    const auto line = configuration::BuildTrackGeometry(record);
    const auto& preview = *session.preview();
    const auto& frames = preview.path_frames;
    const double start = line.start_track_station_meters();
    std::vector<double> stations{start};
    for (std::size_t i = 1; i < frames.size(); ++i) {
        const auto& p = frames[i].origin_in_inertial_meters();
        const double seed =
            stations.back() + (p - frames[i - 1].origin_in_inertial_meters()).head<2>().norm();
        stations.push_back(line.ProjectPointOntoSeededBranch(p, seed).track_station_meters());
    }
    Require(std::abs(stations.back() - line.end_track_station_meters()) < 1e-8,
            "track drawing stopped before the end of the line");
    double largest = 0;
    const auto measure = [&](std::size_t i, double s) {
        const double t = (s - stations[i - 1]) / (stations[i] - stations[i - 1]);
        const auto actual = line.EvaluateTrackFrame(s).pose();
        const auto point = [](const auto& pose, const auto& q) -> Eigen::Vector3d {
            return pose.origin_in_inertial_meters() + pose.rotation_inertial_from_track() * q;
        };
        const auto chord = [&](const Eigen::Vector3d& first, const Eigen::Vector3d& last) {
            const auto offset = (1 - t) * first + t * last;
            largest =
                std::max(largest, (point(actual, offset) - (1 - t) * point(frames[i - 1], first) -
                                   t * point(frames[i], last))
                                      .norm());
        };
        chord(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        for (const auto& section : preview.swept_sections) {
            for (std::size_t j = 0; j < section.size(); ++j) {
                const Eigen::Vector3d vertex(0, section[j][0], section[j][1]);
                chord(vertex, vertex);
                if (j > 0)
                    chord(vertex, {0, section[j - 1][0], section[j - 1][1]});
            }
        }
    };
    for (std::size_t i = 1; i < stations.size(); ++i) {
        for (const double t : {0.25, 0.5, 0.75})
            measure(i, std::lerp(stations[i - 1], stations[i], t));
    }
    for (double s : extra_stations)
        measure(std::upper_bound(stations.begin(), stations.end(), s) - stations.begin(), s);
    Require(largest <= 0.001, "drawn track deviates by " + std::to_string(largest) + " m");
}

// The body's drawing follows an edit to its initial position.
void VerifyEditingInitialPositionMovesBody(const ReferenceVehicle& gz18) {
    const Eigen::Vector3d shift_meters(0.25, -0.125, 0.5);
    const ElementReference bogie_frame{ElementKind::kRigidBody, "front_bogie_frame"};
    VehicleProjectEditingSession session(PlacedProject(gz18), ORVD_TEST_DATA_ROOT);
    Require(session.CheckMechanics().refusals.empty(), "GZ18 did not pass the mechanical check");
    const Eigen::Vector3d origin_before =
        DrawnBody(*session.preview(), bogie_frame.name).origin_in_drawing_frame_meters;
    const Eigen::Vector3d shifted = origin_before + shift_meters;
    Require(session.SetSubjectProperty(bogie_frame, "initial_state.position_meters", shifted)
                .has_value(),
            "the GZ18 front bogie frame's initial position edit was refused");
    Require(session.CheckMechanics().refusals.empty(),
            "GZ18 with a moved front bogie frame did not pass the mechanical check");
    const Eigen::Vector3d origin_after =
        DrawnBody(*session.preview(), bogie_frame.name).origin_in_drawing_frame_meters;
    Require((origin_after - origin_before - shift_meters).norm() <= kCompositionToleranceMeters,
            "editing the GZ18 front bogie frame's initial position did not move its drawing by the "
            "same amount");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 9) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_editing GZ18_VEHICLE GZ18_STARTUP_STATE "
                     "GZ18_CONTACT IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT STRAIGHT_TRACK "
                     "CROSS_SECTION\n");
        return 2;
    }
    try {
        const ReferenceVehicle gz18 =
            editing_verification::LoadReferenceVehicle(argv[1], argv[2], argv[3], argv[7], argv[8]);
        const ReferenceVehicle irw =
            editing_verification::LoadReferenceVehicle(argv[4], argv[5], argv[6], argv[7], argv[8]);

        const std::filesystem::path straight = argv[7];
        const auto directory = straight.parent_path();
        const auto level = configuration::LoadTrackGeometryRecordFromJsonFile(straight);
        const auto curve = configuration::LoadTrackGeometryRecordFromJsonFile(
            directory / "r300_centerline_superelevation_1100m.json");
        const auto graded =
            configuration::LoadTrackGeometryRecordFromJsonFile(directory / "chunshen_station.json");
        VerifySpatialFieldDrawings(gz18, directory.parent_path().parent_path());
        VerifyDrawnTrack(gz18, graded);
        auto short_cant = level;
        using Constant = configuration::ConstantScalarSegment;
        using Blend = configuration::HermiteCubicBlendSegment;
        short_cant.superelevation_profile.segments = {Constant{100, 0}, Blend{0.25, 0, 0.12},
                                                      Blend{0.25, 0.12, 0}, Constant{1899.5, 0}};
        VerifyDrawnTrack(gz18, short_cant, {100.1, 100.25, 100.4});
        auto seam_cant = level;
        seam_cant.superelevation_profile.segments = {Constant{100, 0}, Blend{4, 0, 0.12},
                                                      Blend{5, 0.12, -0.09}, Constant{1891, -0.09}};
        seam_cant.superelevation_profile.seam_transitions = {{1, 2.0}};
        VerifyDrawnTrack(gz18, seam_cant, {103.5, 103.99033672003176, 104.5});
        auto uphill = level;
        std::get<track_geometry::ConstantGradeSegment>(uphill.vertical_profile.segments.front())
            .centerline_upward_grade = 0.04;
        for (const auto* vehicle : {&gz18, &irw}) {
            VerifyInitialPoseAgainstRailwayStartup(*vehicle, level, 0);
            VerifyInitialPoseAgainstRailwayStartup(*vehicle, curve, 300);
            VerifyInitialPoseAgainstRailwayStartup(*vehicle, graded, 4200);
            // Every body stands on the 4% tangent before the start of the line.
            VerifyInitialPoseAgainstRailwayStartup(*vehicle, uphill, -50);
        }
        VerifyPropertyDescriptions();
        VerifyTimeProperties();
        VerifyPropertySections();
        VerifyPrimarySuspensionEdit(gz18);
        VerifyEditRefusals(gz18);
        VerifyReferenceVehicleChecks(gz18);
        VerifyReferenceVehicleChecks(irw);
        VerifyRefusedAssemblyKeepsOlderPreview(gz18);
        VerifyContactDeclarationRefusalKeepsOlderPreview(irw);
        VerifyCheckRefusesBeforeAssembly(gz18);
        VerifyCheckLocations(gz18);
        VerifyPreviewPlacesWhatTheModelPlaces(gz18);
        VerifyPreviewPlacesWhatTheModelPlaces(irw);
        VerifyWheelsPointToTheirSides(gz18);
        VerifyWheelsPointToTheirSides(irw);
        VerifyEditingInitialPositionMovesBody(gz18);
        std::puts(
            "vehicle project editing: property descriptions, edits, refusals, history, checks and "
            "preview passed for the property probe, GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project editing: %s\n", error.what());
        return 1;
    }
}
